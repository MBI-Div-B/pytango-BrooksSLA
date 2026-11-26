#!/usr/bin/python3 -u
# -*- coding: utf-8 -*-
"""Tango device server for Brooks SLA pressure/flow controllers.

Author: Martin Hennecke
"""

from enum import IntEnum
import logging
import math
import struct
import threading
import time

from tango import AttrQuality, AttrWriteType, DevState, Except
from tango.server import Device, attribute, command, device_property, run

from .Brooks import Brooks


logger = logging.getLogger(__name__)


class ValveState(IntEnum):
    controlled = 0
    open = 1
    closed = 2
    unknown = 3


__all__ = ["BrooksSLA", "main"]


class BrooksSLA(Device):
    Port = device_property(dtype='DevString', doc='Serial port, e.g. /dev/ttyBrooks')
    ID = device_property(dtype='DevString', doc='Controller serial number/tag')
    ReadbackPollPeriod = device_property(
        dtype='DevDouble', default_value=1.0,
        doc='Seconds between acquisition cycles; cycles never overlap.'
    )
    ReadbackMaxAge = device_property(
        dtype='DevDouble', default_value=5.0,
        doc='Maximum age of any cached reading in seconds; must exceed ReadbackPollPeriod.'
    )

    Valve = attribute(
        label='Valve state', dtype=ValveState, access=AttrWriteType.READ
    )
    Setpoint_p = attribute(
        label='Setpoint[%]', dtype='DevDouble', access=AttrWriteType.READ_WRITE,
        unit='%', memorized=False, hw_memorized=True
    )
    Setpoint_u = attribute(
        label='Setpoint', dtype='DevDouble', access=AttrWriteType.READ_WRITE,
        unit='mbar', memorized=False, hw_memorized=True
    )
    Readback = attribute(dtype='DevDouble', access=AttrWriteType.READ, unit='mbar')
    LastSuccessfulUpdate = attribute(
        dtype='DevDouble', unit='s',
        doc='Unix timestamp of the last successful acquisition cycle; zero if none.'
    )
    ConsecutiveFailures = attribute(
        dtype='DevLong', doc='Consecutive failed communication/reconnection attempts.'
    )

    _RECONNECT_INITIAL_DELAY = 1.0
    _RECONNECT_MAX_DELAY = 30.0

    def init_device(self):
        if getattr(self, "_poll_thread", None) is not None or getattr(self, "sla", None) is not None:
            self.delete_device()
        Device.init_device(self)
        self.set_state(DevState.INIT)
        self.sla = None
        self._poll_thread = None
        self._poll_stop = threading.Event()
        self._poll_wake = threading.Event()
        self._io_lock = threading.Lock()
        self._data_lock = threading.Lock()
        self._samples = {}
        self._error = "Waiting for the first acquisition"
        self._configuration_error = None
        self._failures = 0
        self._retry_at = 0.0
        self._last_success = 0.0
        self._unit = None
        self._configured_unit = None
        self._stopping = False

        if not isinstance(self.ID, str) or len(self.ID) < 8 or not isinstance(self.Port, str) or not self.Port:
            self._configuration_error = "ID must contain at least eight characters and Port must be set"
        elif (not math.isfinite(self.ReadbackPollPeriod) or self.ReadbackPollPeriod <= 0 or
                not math.isfinite(self.ReadbackMaxAge) or
                self.ReadbackMaxAge <= self.ReadbackPollPeriod):
            self._configuration_error = (
                "ReadbackPollPeriod must be finite and positive; "
                "ReadbackMaxAge must be finite and greater than ReadbackPollPeriod"
            )
        if self._configuration_error:
            self.error_stream(self._configuration_error)
            return

        with self._io_lock:
            try:
                self._connect(reset=True)
            except (OSError, ValueError, struct.error) as exc:
                self._record_failure(exc)
                self._disconnect()
        self._apply_units()
        self._poll_thread = threading.Thread(
            target=self._poll_controller, name="Brooks-controller-poll", daemon=True
        )
        self._poll_thread.start()

    def _disconnect(self):
        sla, self.sla = self.sla, None
        if sla is not None:
            try:
                sla.close()
            except OSError:
                logger.exception("Could not close the Brooks serial connection")

    def _connect(self, reset=False, accept_unit_change=False):
        self._disconnect()
        with self._data_lock:
            self._samples.clear()
            self._error = "Waiting for acquisition after connection"
        self.sla = Brooks(self.ID, self.Port)
        if reset:
            self.sla.set_flow_percent(0)
            self.sla.set_ValveStatus(2)
        unit = self.sla.read_OpSettings()[1]
        with self._data_lock:
            if self._unit is not None and unit != self._unit and not (reset or accept_unit_change):
                raise IOError("Controller units changed from {} to {}; run Reconnect to accept".format(
                    self._unit, unit
                ))
            self._unit = unit

    def _apply_units(self):
        with self._data_lock:
            unit = self._unit
        self._configure_units(unit)

    def _configure_units(self, unit):
        if unit is not None and unit != self._configured_unit:
            for name in ("Setpoint_u", "Readback"):
                attr = self.get_device_attr().get_attr_by_name(name)
                properties = attr.get_properties()
                properties.unit = unit
                attr.set_properties(properties)
            self._configured_unit = unit

    def always_executed_hook(self):
        self._apply_units()

    def delete_device(self):
        self._stopping = True
        stop = getattr(self, "_poll_stop", None)
        if stop is not None:
            stop.set()
            self._poll_wake.set()
        thread = getattr(self, "_poll_thread", None)
        if thread is not None:
            thread.join()
            self._poll_thread = None
        if hasattr(self, "_io_lock"):
            with self._io_lock:
                self._disconnect()
        self.set_state(DevState.OFF)
        self.set_status("The device is stopped")

    def _record_failure(self, exc):
        with self._data_lock:
            first_failure = self._failures == 0
            self._failures += 1
            self._error = "Controller communication failed: {}".format(exc)
            self._retry_at = time.monotonic() + min(
                self._RECONNECT_INITIAL_DELAY * 2 ** min(self._failures - 1, 16),
                self._RECONNECT_MAX_DELAY
            )
        if first_failure:
            logger.error("Controller %s communication failed: %s", self.ID, exc)

    def _acquire(self):
        pressure = self.sla.read_flow()
        pressure_sample = (pressure, time.time(), time.monotonic())
        percent, selected = self.sla.get_flow()
        setpoint_time = time.time(), time.monotonic()
        valve = ValveState(self.sla.get_ValveStatus())
        valve_sample = (valve, time.time(), time.monotonic())
        with self._data_lock:
            recovered = self._failures > 0
            self._samples = {
                "Readback": pressure_sample,
                "Setpoint_p": (percent,) + setpoint_time,
                "Setpoint_u": (selected,) + setpoint_time,
                "Valve": valve_sample,
            }
            self._last_success = time.time()
            self._error = None
            self._failures = 0
            self._retry_at = 0.0
        if recovered:
            logger.info("Controller %s communication recovered", self.ID)

    def _reconnect_delay(self):
        with self._data_lock:
            return max(0, self._retry_at - time.monotonic())

    def _poll_controller(self):
        # Never acquire Tango's device monitor here: deletion joins this thread.
        delay = self._reconnect_delay() if self._failures else 0
        while not self._poll_stop.is_set():
            self._poll_wake.wait(delay)
            self._poll_wake.clear()
            if self._poll_stop.is_set():
                break
            started = time.monotonic()
            with self._io_lock:
                try:
                    if self.sla is None:
                        delay = self._reconnect_delay()
                        if delay > 0:
                            continue
                        self._connect()
                    self._acquire()
                except (OSError, ValueError, struct.error) as exc:
                    self._record_failure(exc)
                    self._disconnect()
                    delay = self._reconnect_delay()
                else:
                    delay = max(0, self.ReadbackPollPeriod - (time.monotonic() - started))

    def _health(self):
        with self._data_lock:
            error = self._configuration_error or self._error
            samples = self._samples.copy()
            failures = self._failures
        if self._stopping:
            return DevState.OFF, "The device is stopped"
        if error:
            state = DevState.FAULT if failures or self._configuration_error else DevState.INIT
            return state, error
        if any(time.monotonic() - sample[2] > self.ReadbackMaxAge for sample in samples.values()):
            return DevState.FAULT, "Cached controller readings are stale"
        sample = samples.get("Valve")
        if sample is None:
            return DevState.UNKNOWN, "Waiting for measured valve state"
        valve = sample[0]
        states = {
            ValveState.controlled: DevState.ON,
            ValveState.open: DevState.OPEN,
            ValveState.closed: DevState.CLOSE,
            ValveState.unknown: DevState.UNKNOWN,
        }
        return states[valve], "Valve is {}".format(valve.name)

    def dev_state(self):
        return self._health()[0]

    def dev_status(self):
        return self._health()[1]

    def _read_cached(self, name):
        with self._data_lock:
            sample = self._samples.get(name)
            error = self._configuration_error or self._error
            unit = self._unit
        if self._stopping:
            error = "The device is stopped"
        if error is None and sample is None:
            error = "No {} measurement available yet".format(name)
        if error is None and time.monotonic() - sample[2] > self.ReadbackMaxAge:
            error = "Last {} measurement is older than {:g} seconds".format(
                name, self.ReadbackMaxAge
            )
        if error is not None:
            Except.throw_exception(
                "ReadbackUnavailable" if name == "Readback" else "AttributeUnavailable",
                error, "BrooksSLA.read_{}".format(name)
            )
        self._configure_units(unit)
        return sample[0], sample[1], AttrQuality.ATTR_VALID

    def read_Readback(self):
        return self._read_cached("Readback")

    def read_Valve(self):
        return self._read_cached("Valve")

    def read_Setpoint_p(self):
        return self._read_cached("Setpoint_p")

    def read_Setpoint_u(self):
        return self._read_cached("Setpoint_u")

    def read_LastSuccessfulUpdate(self):
        with self._data_lock:
            return self._last_success

    def read_ConsecutiveFailures(self):
        with self._data_lock:
            return self._failures

    def _require_connection(self):
        if self.sla is None:
            raise IOError("Controller is disconnected; waiting for reconnection")

    def _write_failed(self, exc, origin):
        self._record_failure(exc)
        self._disconnect()
        self._poll_wake.set()
        Except.throw_exception("ControllerWriteFailed", str(exc), origin)

    def _write_setpoint(self, value, percent):
        try:
            if not math.isfinite(value):
                raise ValueError("Setpoint must be finite")
            struct.pack('>f', value)
        except (ValueError, OverflowError, struct.error) as exc:
            Except.throw_exception("InvalidSetpoint", str(exc), "BrooksSLA.write_Setpoint")
        with self._io_lock:
            try:
                self._require_connection()
                response = (self.sla.set_flow_percent(value) if percent
                            else self.sla.set_flow_unit(value))
                timestamp = time.time(), time.monotonic()
                with self._data_lock:
                    self._samples["Setpoint_p"] = (response[2][0],) + timestamp
                    self._samples["Setpoint_u"] = (response[4],) + timestamp
            except (OSError, ValueError, struct.error) as exc:
                self._write_failed(exc, "BrooksSLA.write_Setpoint")
        self._poll_wake.set()

    def write_Setpoint_p(self, value):
        self._write_setpoint(value, percent=True)

    def write_Setpoint_u(self, value):
        self._write_setpoint(value, percent=False)

    def _write_valve(self, state):
        with self._io_lock:
            try:
                self._require_connection()
                self.sla.set_ValveStatus(state)
                # Analog override can differ from the acknowledged digital command.
                with self._data_lock:
                    self._samples.pop("Valve", None)
            except (OSError, ValueError, struct.error) as exc:
                self._write_failed(exc, "BrooksSLA.write_Valve")
        self._poll_wake.set()

    @command
    def Control(self):
        self._write_valve(0)

    @command
    def Open(self):
        self._write_valve(1)

    @command
    def Close(self):
        self._write_valve(2)

    @command
    def Reconnect(self):
        """Reconnect and refresh measurements without changing controller settings."""
        if self._configuration_error:
            Except.throw_exception("InvalidConfiguration", self._configuration_error,
                                   "BrooksSLA.Reconnect")
        with self._io_lock:
            try:
                self._connect(accept_unit_change=True)
                self._acquire()
            except (OSError, ValueError, struct.error) as exc:
                self._record_failure(exc)
                self._disconnect()
                Except.throw_exception("ReconnectFailed", str(exc), "BrooksSLA.Reconnect")
        self._apply_units()
        self._poll_wake.set()


def main(args=None, **kwargs):
    return run((BrooksSLA,), args=args, **kwargs)


if __name__ == '__main__':
    main()
