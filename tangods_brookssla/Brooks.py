#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Driver for Brooks S-protocol controllers.

Original driver authors: TS and Martin Hennecke.
"""

import logging
import math
import struct
import threading
import time

import serial


logger = logging.getLogger(__name__)


class _ResponseTimeout(OSError):
    """No complete, valid matching frame arrived before the deadline."""


class Brooks:
    _READ_COMMANDS = frozenset((1, 11, 48, 50, 150, 159, 179, 190, 192, 222, 230, 235, 237))
    _READ_ATTEMPTS = 3
    _READ_RETRY_DELAY = 0.05

    __PressureUnits = {
        1: 'ln of H2O', 2: 'ln of Hg', 3: 'Ft of H2O', 6: 'PSI', 7: 'bar',
        8: 'mbar', 11: 'Pa', 12: 'kPa', 13: 'Torr', 14: 'std. atm.',
        240: 'kg/cm2', 241: 'mTorr', 242: 'mm Hg', 243: 'gr/cm2', 244: 'cm of H2O'
    }
    __TemperatureUnits = {32: 'Celsius', 33: 'Fahrenheit', 34: 'Udefined', 35: 'Kelvin'}
    __DensityUnits = {
        91: 'g/cm3', 92: 'kg/cm3', 93: 'lb/gal', 94: 'lb/ft3',
        95: 'g/ml', 96: 'kg/l', 97: 'g/l', 98: 'lb/in3'
    }

    def __init__(self, device, port='/dev/ttyBrooks'):
        tag = self.pack(device[-8:])
        self._comm_lock = threading.Lock()
        self.ser = serial.Serial(
            port, 19200, parity=serial.PARITY_ODD, bytesize=serial.EIGHTBITS,
            stopbits=serial.STOPBITS_ONE, timeout=1, write_timeout=1
        )
        try:
            response = bytes.fromhex(self.comm('8280000000000b06' + tag))
            if len(response) != 14 or response[2] != 254 or response[3] != 10:
                raise IOError("Invalid device identification response")
            # Retain the secondary-master addressing used by the original driver.
            address = bytes([response[3], response[4]]) + response[-3:]
            self.long_address = address.hex()
        except (OSError, ValueError):
            self.close()
            raise

    def Units(self, unitCode, parameter):
        try:
            return parameter[unitCode]
        except KeyError as exc:
            raise ValueError("Unknown unit code: {}".format(unitCode)) from exc

    def pack(self, input_string):
        """Encode an eight-character tag as packed ASCII."""
        if len(input_string) != 8 or any(not 32 <= ord(s) <= 95 for s in input_string):
            raise ValueError("Device tag must contain eight ASCII characters in the range 32-95")
        value = 0
        for character in input_string:
            value = (value << 6) | (ord(character) & 0x3f)
        return value.to_bytes(6, 'big').hex()

    def crc(self, command):
        data = bytes.fromhex(command)
        data = data.lstrip(b'\xff')
        checksum = 0
        for value in data:
            checksum ^= value
        return hex(checksum)

    def comm(self, command):
        """Serialize complete request/reply transactions on the serial port."""
        with self._comm_lock:
            return self._comm(command)

    def close(self):
        with self._comm_lock:
            self.ser.close()

    def _comm(self, command):
        """Retry only known read-only commands after a missing/invalid frame."""
        request = bytes.fromhex(command)
        if len(request) < 8 or request[0] != 0x82 or len(request) != 8 + request[7]:
            raise ValueError("Invalid S-protocol request")
        attempts = self._READ_ATTEMPTS if request[6] in self._READ_COMMANDS else 1
        for attempt in range(1, attempts + 1):
            try:
                return self._exchange(request)
            except _ResponseTimeout:
                if attempt == attempts:
                    raise
                logger.warning(
                    "No valid reply to read-only command %d (attempt %d/%d); retrying",
                    request[6], attempt, attempts
                )
                time.sleep(self._READ_RETRY_DELAY)

    def _exchange(self, request):
        """Receive one matching long frame; never retransmit a request here."""
        message = b'\xff' * 8 + request + bytes([int(self.crc(request.hex()), 16)])
        timeout = self.ser.timeout
        if timeout is None or timeout <= 0:
            raise ValueError("A positive serial response timeout is required")
        self.ser.reset_input_buffer()
        if self.ser.write(message) != len(message):
            raise IOError("Incomplete serial write; command outcome is unknown")
        deadline = time.monotonic() + timeout
        buffer = bytearray()
        received = bytearray()
        error = "No complete matching response"
        try:
            while time.monotonic() < deadline:
                self.ser.timeout = max(0, deadline - time.monotonic())
                chunk = self.ser.read(max(1, self.ser.in_waiting))
                received.extend(chunk)
                buffer.extend(chunk)
                while buffer:
                    if buffer[0] not in (0x82, 0x86):
                        del buffer[0]
                        continue
                    if len(buffer) < 8:
                        break
                    length = 9 + buffer[7]
                    if len(buffer) < length:
                        break
                    reply = bytes(buffer[:length])
                    del buffer[:length]
                    if reply[0] == 0x82:
                        continue
                    if int(self.crc(reply.hex()), 16) != 0:
                        error = "Response checksum mismatch"
                        continue
                    if reply[1:6] != request[1:6] or reply[6] != request[6]:
                        error = "Response address or command mismatch"
                        continue
                    if reply[7] < 2:
                        raise IOError("Missing response status bytes")
                    if reply[8] != 0:
                        raise IOError("Command {} failed with status 0x{:02x}".format(
                            request[6], reply[8]
                        ))
                    return reply[8:-1].hex()
            raise _ResponseTimeout("{} for command {}; TX={}; RX={}; command outcome may be unknown".format(
                error, request[6], message.hex(), received.hex() or "<none>"
            ))
        finally:
            self.ser.timeout = timeout

    def _request(self, command, data=b'', size=None):
        request = ('82' + self.long_address +
                   bytes([command, len(data)]).hex() + data.hex())
        try:
            response = bytes.fromhex(self.comm(request))
        except ValueError as exc:
            raise IOError("Invalid response encoding for command {}".format(command)) from exc
        if len(response) < 2 or response[0] != 0:
            raise IOError("Invalid status for command {}".format(command))
        if size is not None and len(response) != size + 2:
            raise IOError("Invalid response length for command {}".format(command))
        return response

    def _float(self, data):
        value = struct.unpack('>f', data)[0]
        if not math.isfinite(value):
            raise IOError("Non-finite controller value")
        return value

    def read_flow(self):
        """Read the current pressure/flow, command 1."""
        response = self._request(1, size=5)
        return self._float(response[3:])

    def read_AddTransmitterInfo(self):
        response = self._request(48)
        if len(response) < 6:
            raise IOError("Incomplete additional transmitter status")
        return tuple('{:02x}'.format(value) for value in response[2:6])

    def read_DynVarAssign(self):
        response = self._request(50, size=4)
        return tuple('{:02x}'.format(value) for value in response[2:])

    def read_ProcGas(self, gas_code):
        response = self._request(150, bytes([gas_code]))
        if len(response) < 3:
            raise IOError("Incomplete process gas response")
        return response[3:].decode('utf-8')

    def read_FullPressureRange(self, appl_select):
        response = self._request(159, bytes([appl_select]), size=5)
        return (self.Units(response[2], self.__PressureUnits),
                int.from_bytes(response[3:], 'big'))

    def read_CalibPressureRange(self):
        return self._request(179).hex()

    def read_StandTempPress(self):
        response = self._request(190, size=10)
        return (self.Units(response[2], self.__TemperatureUnits),
                (self._float(response[3:7]),),
                self.Units(response[7], self.__PressureUnits),
                (self._float(response[8:12]),))

    def read_OpSettings(self):
        response = self._request(192, size=5)
        return ('{:02x}'.format(response[2]), self.Units(response[3], self.__PressureUnits),
                '{:02x}'.format(response[4]), '{:02x}'.format(response[5]),
                '{:02x}'.format(response[6]))

    def set_PressAppl(self, appl_select):
        response = self._request(194, bytes([appl_select]), size=1)
        return response[2:].hex()

    def set_PressureUnit(self, unit_code):
        response = self._request(198, bytes([unit_code]), size=1)
        return self.Units(response[2], self.__PressureUnits)

    def get_ValveRangeOffset(self):
        response = self._request(222, size=6)
        return response[2:5].hex(), response[5:8].hex()

    def get_ValveStatus(self):
        response = self._request(230, size=1)
        if response[2] not in (0, 1, 2, 3):
            raise IOError("Invalid valve state: {}".format(response[2]))
        return response[2]

    def set_ValveStatus(self, valve_status):
        if valve_status not in (0, 1, 2):
            raise ValueError("Valve override must be 0, 1 or 2")
        response = self._request(231, bytes([valve_status]), size=1)
        if response[2] != valve_status:
            raise IOError("Valve override acknowledgement does not match request")
        return response[2:].hex()

    def _decode_setpoint(self, response):
        if response[2] != 57:
            raise IOError("Invalid setpoint percent unit")
        return self._float(response[3:7]), self._float(response[8:12])

    def get_flow(self):
        """Read both setpoint representations in one transaction, command 235."""
        return self._decode_setpoint(self._request(235, size=10))

    def _set_flow(self, unit, value):
        if not math.isfinite(value):
            raise ValueError("Setpoint must be finite")
        response = self._request(236, bytes([unit]) + struct.pack('>f', value), size=10)
        percent, selected = self._decode_setpoint(response)
        return (response[:2].hex(), response[2], (percent,),
                self.Units(response[7], self.__PressureUnits), selected)

    def set_flow_percent(self, flowrate):
        return self._set_flow(57, flowrate)

    def set_flow_unit(self, flowrate):
        return self._set_flow(250, flowrate)

    def get_ValveRange(self):
        response = self._request(237, size=3)
        valve_range = int.from_bytes(response[2:], 'big')
        return valve_range, valve_range / 62500
