import functools
import operator
import threading
import time
import unittest
from unittest.mock import patch

from tangods_brookssla.Brooks import Brooks


ADDRESS = bytes.fromhex("8a64010203")


def frame(command=1, payload=b"\x00\x00\x08\x3f\xff\xff\xff", address=ADDRESS,
          delimiter=0x86):
    message = bytes([delimiter]) + address + bytes([command, len(payload)]) + payload
    return b"\xff" * 5 + message + bytes([functools.reduce(operator.xor, message)])


class SerialReply:
    def __init__(self, chunks):
        self.chunks = list(chunks)
        self.timeout = 0.1
        self.writes = []
        self.closed = False

    @property
    def in_waiting(self):
        return len(self.chunks[0]) if self.chunks else 0

    def reset_input_buffer(self):
        pass

    def write(self, data):
        self.writes.append(data)
        return len(data)

    def read(self, size):
        if self.chunks:
            data = self.chunks[0][:size]
            self.chunks[0] = self.chunks[0][size:]
            if not self.chunks[0]:
                self.chunks.pop(0)
            return data
        time.sleep(self.timeout)
        return b""

    def close(self):
        self.closed = True


class ProtocolTests(unittest.TestCase):
    def driver(self, chunks):
        driver = Brooks.__new__(Brooks)
        driver._comm_lock = threading.Lock()
        driver.long_address = ADDRESS.hex()
        driver.ser = SerialReply(chunks)
        return driver

    def test_fragmented_reply_preserves_ff_in_measurement(self):
        reply = frame()
        driver = self.driver([reply[:3], reply[3:8], reply[8:12], reply[12:]])
        self.assertAlmostEqual(driver.read_flow(), 1.9999998807907104)
        self.assertEqual(len(driver.ser.writes), 1)

    def test_ignores_echo_and_unrelated_frames_until_matching_reply(self):
        echo = frame(payload=b"", delimiter=0x82)
        driver = self.driver([
            echo + frame(address=bytes.fromhex("8a64010204")) +
            frame(command=235) + frame()
        ])
        self.assertAlmostEqual(driver.read_flow(), 1.9999998807907104)
        self.assertEqual(len(driver.ser.writes), 1)

    def test_corrupted_frame_does_not_prevent_later_valid_reply(self):
        corrupt = frame()[:-1] + bytes([frame()[-1] ^ 1])
        driver = self.driver([corrupt, frame()])
        self.assertAlmostEqual(driver.read_flow(), 1.9999998807907104)

    def test_slow_fragmented_reply_is_not_retransmitted(self):
        reply = frame()
        driver = self.driver([reply[:10], reply[10:]])
        read = driver.ser.read
        delayed = False

        def delayed_read(size):
            nonlocal delayed
            if not delayed:
                time.sleep(0.06)
                delayed = True
            return read(size)

        driver.ser.timeout = 0.2
        with patch.object(driver.ser, "read", side_effect=delayed_read):
            self.assertAlmostEqual(driver.read_flow(), 1.9999998807907104)
        self.assertEqual(len(driver.ser.writes), 1)

    def test_invalid_or_missing_read_replies_have_bounded_retries(self):
        for reply in (b"", frame()[:-3], frame()[:-1] + bytes([frame()[-1] ^ 1]),
                      frame(address=b"\x8a\x64\x00\x00\x00"), frame(command=235)):
            with self.subTest(reply=reply):
                driver = self.driver([reply] if reply else [])
                driver.ser.timeout = 0.02
                started = time.monotonic()
                with self.assertLogs("tangods_brookssla.Brooks", level="WARNING") as logs:
                    with self.assertRaises(OSError):
                        driver.read_flow()
                self.assertLess(time.monotonic() - started, 0.3)
                self.assertEqual(len(driver.ser.writes), 3)
                self.assertEqual(len(logs.records), 2)

    def test_timeout_preserves_received_bytes_for_hardware_diagnostics(self):
        partial = frame()[:-3]
        driver = self.driver([partial])
        driver.ser.timeout = 0.02
        with self.assertRaises(OSError) as failure:
            driver._exchange(bytes.fromhex("82" + ADDRESS.hex() + "0100"))
        self.assertIn("TX=" + driver.ser.writes[0].hex(), str(failure.exception))
        self.assertIn("RX=" + partial.hex(), str(failure.exception))

    def test_missing_read_reply_recovers_on_second_identical_request(self):
        driver = self.driver([])
        driver.ser.timeout = 0.02
        write = driver.ser.write

        def reply_on_second_request(data):
            result = write(data)
            if len(driver.ser.writes) == 2:
                driver.ser.chunks = [frame()]
            return result

        with patch.object(driver.ser, "write", side_effect=reply_on_second_request), \
                self.assertLogs("tangods_brookssla.Brooks", level="WARNING"):
            self.assertAlmostEqual(driver.read_flow(), 1.9999998807907104)
        self.assertEqual(len(driver.ser.writes), 2)
        self.assertEqual(driver.ser.writes[0], driver.ser.writes[1])

    def test_discovery_recovers_after_missing_reply(self):
        serial = SerialReply([])
        serial.timeout = 0.02
        write = serial.write

        def reply_on_second_request(data):
            result = write(data)
            if len(serial.writes) == 2:
                serial.chunks = [bytes.fromhex(
                    "ffffffff8680000000000b0e0044fe0a6405050101080180e5e65d"
                )]
            return result

        with patch("tangods_brookssla.Brooks.serial.Serial", return_value=serial), \
                patch.object(serial, "write", side_effect=reply_on_second_request), \
                self.assertLogs("tangods_brookssla.Brooks", level="WARNING"):
            driver = Brooks("42001894")
        try:
            self.assertEqual(driver.long_address, "0a6480e5e6")
            self.assertEqual(len(serial.writes), 2)
        finally:
            driver.close()

    def test_missing_write_acknowledgements_are_never_retried(self):
        for command, payload in ((231, "01"), (236, "3900000000"), (200, "")):
            with self.subTest(command=command):
                driver = self.driver([])
                driver.ser.timeout = 0.02
                request = ("82" + ADDRESS.hex() +
                           bytes([command, len(bytes.fromhex(payload))]).hex() + payload)
                with self.assertRaises(OSError):
                    driver.comm(request)
                self.assertEqual(len(driver.ser.writes), 1)

    def test_rejected_read_is_not_retried(self):
        driver = self.driver([frame(payload=b"\x02\x00")])
        with self.assertRaises(OSError):
            driver.read_flow()
        self.assertEqual(len(driver.ser.writes), 1)

    def test_rejected_write_is_not_reported_as_success_or_replayed(self):
        driver = self.driver([frame(command=231, payload=b"\x02\x00")])
        with self.assertRaises(OSError):
            driver.set_ValveStatus(1)
        self.assertEqual(len(driver.ser.writes), 1)

    def test_discovery_uses_reported_device_type_and_unique_id(self):
        data = bytes.fromhex("fe0a64020501010000010203")
        serial = SerialReply([frame(command=11, payload=b"\x00\x00" + data,
                                   address=bytes.fromhex("8000000000"))])
        with patch("tangods_brookssla.Brooks.serial.Serial", return_value=serial):
            driver = Brooks("12345678")
        self.assertEqual(driver.long_address, "0a64010203")
        self.assertFalse(serial.closed)

    def test_captured_sla_replies_use_secondary_master_for_device_specific_commands(self):
        serial = SerialReply([
            bytes.fromhex("ffffffff8680000000000b0e0044fe0a6405050101080180e5e65d"),
            bytes.fromhex("ffffffffff860a6480e5e6eb0c004439000000000800000000f9"),
        ])
        with patch("tangods_brookssla.Brooks.serial.Serial", return_value=serial):
            driver = Brooks("42001894")
        try:
            self.assertEqual(driver.get_flow(), (0.0, 0.0))
            self.assertEqual(
                serial.writes[1].hex(),
                "ffffffffffffffff820a6480e5e6eb0084"
            )
        finally:
            driver.close()

    def test_request_ends_at_checksum_without_converter_padding(self):
        driver = self.driver([frame()])
        driver.read_flow()
        message = driver.ser.writes[0]
        request = message.lstrip(b"\xff")
        self.assertEqual(len(request), 9 + request[7])
        self.assertEqual(functools.reduce(operator.xor, request), 0)

    def test_invalid_discovery_closes_port(self):
        serial = SerialReply([frame(command=11, payload=b"\x00\x00\xfe",
                                   address=bytes.fromhex("8000000000"))])
        with patch("tangods_brookssla.Brooks.serial.Serial", return_value=serial):
            with self.assertRaises(OSError):
                Brooks("12345678")
        self.assertTrue(serial.closed)


if __name__ == "__main__":
    unittest.main()
