import importlib
import struct
import threading
import time
import unittest
from unittest.mock import Mock, patch

import tango
from tango.test_context import DeviceTestContext

from tangods_brookssla.Brooks import Brooks
from tangods_brookssla.BrooksSLA import BrooksSLA


class FakeBrooks:
    state = {}
    trace = []

    @classmethod
    def reset(cls):
        cls.state = {
            "pressure": 12.5, "percent": 0.0, "selected": 0.0, "valve": 2,
            "unit": "mbar", "failure": None, "connect_failure": False,
        }
        cls.trace = []

    def __init__(self, device, port):
        self.trace.append(("connect", time.monotonic()))
        if self.state["connect_failure"]:
            raise IOError("Port unavailable")
        self.started = threading.Event()
        self.release = threading.Event()
        self.release.set()
        self.closed = False

    def read_flow(self):
        self.trace.append(("pressure", time.monotonic()))
        self.started.set()
        if not self.release.wait(3):
            raise IOError("Test controller timed out")
        if self.state["failure"]:
            raise IOError(self.state["failure"])
        return self.state["pressure"]

    def close(self):
        self.closed = True

    def set_flow_percent(self, value):
        self.trace.append(("set_percent", value))
        self.state["percent"] = value
        self.state["selected"] = value * 2
        return self.acknowledgement()

    def set_flow_unit(self, value):
        self.trace.append(("set_selected", value))
        self.state["selected"] = value
        self.state["percent"] = value / 2
        return self.acknowledgement()

    def acknowledgement(self):
        return ("0000", 57, (self.state["percent"],),
                self.state["unit"], self.state["selected"])

    def get_flow(self):
        self.trace.append(("setpoints", time.monotonic()))
        return self.state["percent"], self.state["selected"]

    def set_ValveStatus(self, value):
        self.trace.append(("set_valve", value))
        self.state["valve"] = value
        return "{:02x}".format(value)

    def get_ValveStatus(self):
        self.trace.append(("valve", time.monotonic()))
        return self.state["valve"]

    def read_OpSettings(self):
        return None, self.state["unit"]


class ReadbackTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        FakeBrooks.reset()
        module = importlib.import_module("tangods_brookssla.BrooksSLA")
        cls.driver_patch = patch.object(module, "Brooks", FakeBrooks)
        cls.driver_patch.start()
        cls.backoff_patch = patch.multiple(
            BrooksSLA, _RECONNECT_INITIAL_DELAY=0.05, _RECONNECT_MAX_DELAY=0.2
        )
        cls.backoff_patch.start()
        cls.context = DeviceTestContext(
            BrooksSLA,
            properties={"ID": "12345678", "Port": "fake", "ReadbackPollPeriod": 0.05},
            process=False,
        )
        cls.proxy = cls.context.__enter__()

    @classmethod
    def tearDownClass(cls):
        cls.context.__exit__(None, None, None)
        cls.driver_patch.stop()
        cls.backoff_patch.stop()

    def setUp(self):
        FakeBrooks.reset()
        self.proxy.Init()
        self.device = tango.Util.instance().get_device_by_name(self.proxy.dev_name())
        self.driver = self.device.sla
        self.addCleanup(self.driver.release.set)
        self.wait_for(lambda: len(self.device._samples) == 4 and self.device._error is None)

    def wait_for(self, condition):
        deadline = time.monotonic() + 2
        while time.monotonic() < deadline:
            if condition():
                return
            time.sleep(0.005)
        self.fail("Timed out waiting for poll worker")

    def block_poll(self):
        self.driver.release.clear()
        self.driver.started.clear()
        self.assertTrue(self.driver.started.wait(1))

    def test_all_reads_are_cached_and_keep_measurement_timestamps(self):
        self.block_poll()
        names = ["Readback", "Setpoint_p", "Setpoint_u", "Valve"]
        first = self.proxy.read_attributes(names)
        transactions = len(FakeBrooks.trace)
        started = time.monotonic()
        for _ in range(20):
            for current, original in zip(self.proxy.read_attributes(names), first):
                self.assertEqual(current.value, original.value)
                self.assertEqual(current.quality, tango.AttrQuality.ATTR_VALID)
                self.assertEqual(current.time.totime(), original.time.totime())
        self.assertLess(time.monotonic() - started, 0.2)
        self.assertEqual(len(FakeBrooks.trace), transactions)
        self.assertFalse(self.driver.release.is_set())

    def test_failure_is_reported_and_next_success_recovers(self):
        last_success = self.proxy.LastSuccessfulUpdate
        start = len(FakeBrooks.trace)
        with self.assertLogs("tangods_brookssla.BrooksSLA", level="INFO") as logs:
            FakeBrooks.state["failure"] = "Disconnected"
            self.wait_for(lambda: self.device._failures >= 3)
            self.assertEqual(self.proxy.State(), tango.DevState.FAULT)
            self.assertIn("Disconnected", self.proxy.Status())
            self.assertGreaterEqual(self.proxy.ConsecutiveFailures, 3)
            self.assertEqual(self.proxy.LastSuccessfulUpdate, last_success)
            with self.assertRaises(tango.DevFailed):
                self.proxy.read_attribute("Readback")
            FakeBrooks.state["pressure"] = -1.0
            FakeBrooks.state["failure"] = None
            self.wait_for(lambda: self.device._error is None)
            self.wait_for(lambda: len(logs.records) >= 2)
        self.assertEqual([record.levelname for record in logs.records], ["ERROR", "INFO"])
        self.assertEqual(self.proxy.Readback, -1.0)
        self.assertEqual(self.proxy.ConsecutiveFailures, 0)
        self.assertGreater(self.proxy.LastSuccessfulUpdate, last_success)
        operations = FakeBrooks.trace[start:]
        self.assertFalse(any(name.startswith("set_") for name, _ in operations))
        connections = [stamp for name, stamp in operations if name == "connect"]
        self.assertGreaterEqual(connections[1] - connections[0], 0.08)

    def test_missing_and_stale_samples_are_errors(self):
        self.block_poll()
        with self.device._data_lock:
            self.device._samples.pop("Readback")
        with self.assertRaises(tango.DevFailed):
            self.proxy.read_attribute("Readback")
        with self.device._data_lock:
            self.device._samples["Readback"] = (12.5, time.time(), 100.0)
        with patch("tangods_brookssla.BrooksSLA.time.monotonic", return_value=105.0):
            self.assertEqual(self.proxy.Readback, 12.5)
        with patch("tangods_brookssla.BrooksSLA.time.monotonic", return_value=105.001):
            with self.assertRaises(tango.DevFailed) as failure:
                self.proxy.read_attribute("Readback")
        self.assertIn("older than 5 seconds", str(failure.exception))
        with patch.object(BrooksSLA, "ReadbackMaxAge", 10.0), \
                patch("tangods_brookssla.BrooksSLA.time.monotonic", return_value=109.0):
            self.assertEqual(self.proxy.Readback, 12.5)

    def test_reinitialization_stops_worker_and_closes_old_connection(self):
        old_driver = self.driver
        old_thread = self.device._poll_thread
        self.block_poll()
        release_timer = threading.Timer(0.05, old_driver.release.set)
        release_timer.start()
        try:
            self.proxy.Init()
        finally:
            release_timer.join()
        self.assertFalse(old_thread.is_alive())
        self.assertTrue(old_driver.closed)
        self.assertIsNot(self.device.sla, old_driver)
        self.assertTrue(self.device._poll_thread.is_alive())

    def test_startup_connection_failure_recovers_without_resetting_controller(self):
        FakeBrooks.state.update(connect_failure=True, percent=25.0, selected=50.0, valve=1)
        with self.assertLogs("tangods_brookssla.BrooksSLA", level="ERROR"):
            self.proxy.Init()
        self.assertIsNone(self.device.sla)
        self.assertTrue(self.device._poll_thread.is_alive())
        self.assertEqual(self.proxy.State(), tango.DevState.FAULT)
        with self.assertRaises(tango.DevFailed) as failure:
            self.proxy.read_attribute("Readback")
        self.assertIn("Port unavailable", str(failure.exception))
        FakeBrooks.state["connect_failure"] = False
        self.wait_for(lambda: self.device._error is None)
        self.assertEqual(self.proxy.Setpoint_p, 25.0)
        self.assertEqual(self.proxy.Setpoint_u, 50.0)
        self.assertEqual(self.proxy.State(), tango.DevState.OPEN)

    def test_manual_reconnect_preserves_settings_and_refreshes_units(self):
        FakeBrooks.state.update(percent=25.0, selected=50.0, valve=1, unit="bar")
        start = len(FakeBrooks.trace)
        self.proxy.Reconnect()
        self.assertTrue(self.driver.closed)
        self.assertEqual(self.proxy.Setpoint_p, 25.0)
        self.assertEqual(self.proxy.Setpoint_u, 50.0)
        self.assertEqual(self.proxy.State(), tango.DevState.OPEN)
        self.assertEqual(self.proxy.get_attribute_config("Readback").unit, "bar")
        self.assertFalse(any(name.startswith("set_") for name, _ in FakeBrooks.trace[start:]))

    def test_automatic_reconnect_rejects_unexpected_unit_change_until_acknowledged(self):
        with self.assertLogs("tangods_brookssla.BrooksSLA", level="ERROR"):
            FakeBrooks.state["failure"] = "Disconnected"
            self.wait_for(lambda: self.device._failures > 0)
            FakeBrooks.state.update(failure=None, unit="bar")
            self.wait_for(lambda: "units changed" in (self.device._error or ""))
            self.assertEqual(self.proxy.State(), tango.DevState.FAULT)
            with self.assertRaises(tango.DevFailed):
                self.proxy.read_attribute("Readback")
        self.proxy.Reconnect()
        self.assertEqual(self.proxy.Readback, 12.5)
        self.assertEqual(self.proxy.get_attribute_config("Readback").unit, "bar")

    def test_acknowledged_setpoint_writes_refresh_both_cached_values(self):
        self.proxy.Setpoint_p = 20.0
        self.assertEqual(self.proxy.Setpoint_p, 20.0)
        self.assertEqual(self.proxy.Setpoint_u, 40.0)
        self.proxy.Setpoint_u = 30.0
        self.assertEqual(self.proxy.Setpoint_p, 15.0)
        self.assertEqual(self.proxy.Setpoint_u, 30.0)

    def test_rejected_write_is_reported_and_never_automatically_replayed(self):
        start = time.monotonic()
        trace_start = len(FakeBrooks.trace)
        with patch.object(FakeBrooks, "set_flow_unit", side_effect=IOError("Rejected")) as write, \
                self.assertLogs("tangods_brookssla.BrooksSLA", level="ERROR"):
            with self.assertRaises(tango.DevFailed) as failure:
                self.proxy.Setpoint_u = 30.0
            self.assertIn("Rejected", str(failure.exception))
            self.wait_for(lambda: self.device._error is None)
            write.assert_called_once_with(30.0)
        connections = [stamp for name, stamp in FakeBrooks.trace[trace_start:] if name == "connect"]
        self.assertGreaterEqual(connections[0] - start, 0.04)

    def test_valve_and_device_state_follow_measured_state_without_read_side_effects(self):
        for valve, state in ((0, tango.DevState.ON), (1, tango.DevState.OPEN),
                             (2, tango.DevState.CLOSE), (3, tango.DevState.UNKNOWN)):
            with self.subTest(valve=valve):
                FakeBrooks.state["valve"] = valve
                self.wait_for(lambda: self.device._samples["Valve"][0] == valve)
                self.assertEqual(self.proxy.State(), state)
                self.assertEqual(self.proxy.Valve, valve)
        self.proxy.Close()
        self.wait_for(lambda: self.device._samples.get("Valve", (None,))[0] == 2)
        self.assertEqual(self.proxy.State(), tango.DevState.CLOSE)

    def test_invalid_freshness_configuration_fails_explicitly_without_retrying(self):
        with patch.object(BrooksSLA, "ReadbackMaxAge", self.device.ReadbackPollPeriod):
            self.proxy.Init()
            self.assertEqual(self.proxy.State(), tango.DevState.FAULT)
            self.assertIsNone(self.device._poll_thread)
            with self.assertRaises(tango.DevFailed):
                self.proxy.Reconnect()


class DriverTests(unittest.TestCase):
    def test_pressure_response_validation(self):
        driver = Brooks.__new__(Brooks)
        driver.long_address = "8a64010203"
        driver.comm = Mock()
        for value in (12.5, -1.0):
            driver.comm.return_value = "000008" + struct.pack(">f", value).hex()
            self.assertEqual(driver.read_flow(), value)
        for response in ("Error", "", "00000800", "000008xxxxxxxx", "01000841480000",
                         "000008" + struct.pack(">f", float("nan")).hex(),
                         "000008" + struct.pack(">f", float("inf")).hex()):
            with self.subTest(response=response):
                driver.comm.return_value = response
                with self.assertRaises(OSError):
                    driver.read_flow()

    def test_setpoint_decoding_and_acknowledgement_preserve_both_values(self):
        driver = Brooks.__new__(Brooks)
        driver.long_address = "8a64010203"
        response = "000039" + struct.pack(">f", 20).hex() + "08" + struct.pack(">f", 40).hex()
        driver.comm = Mock(return_value=response)
        self.assertEqual(driver.get_flow(), (20.0, 40.0))
        self.assertEqual(driver.set_flow_percent(20), ("0000", 57, (20.0,), "mbar", 40.0))
        for invalid in ("0000", response[:4] + "08" + response[6:],
                        response[:6] + struct.pack(">f", float("nan")).hex() + response[14:]):
            with self.subTest(response=invalid):
                driver.comm.return_value = invalid
                with self.assertRaises(OSError):
                    driver.get_flow()

    def test_unknown_units_and_invalid_valve_responses_are_explicit_errors(self):
        driver = Brooks.__new__(Brooks)
        driver.long_address = "8a64010203"
        with self.assertRaises(ValueError):
            driver.Units(99, {8: "mbar"})
        driver.comm = Mock(return_value="000003")
        self.assertEqual(driver.get_ValveStatus(), 3)
        for invalid in ("0000", "000007"):
            driver.comm.return_value = invalid
            with self.assertRaises(OSError):
                driver.get_ValveStatus()

    def test_serial_transactions_cannot_overlap(self):
        driver = Brooks.__new__(Brooks)
        driver._comm_lock = threading.Lock()
        first_entered = threading.Event()
        release = threading.Event()
        second_entered = threading.Event()

        def transaction(command):
            if command == "pressure":
                first_entered.set()
                release.wait(2)
            else:
                second_entered.set()

        driver._comm = transaction
        first = threading.Thread(target=driver.comm, args=("pressure",))
        second = threading.Thread(target=driver.comm, args=("setpoint",))
        first.start()
        try:
            self.assertTrue(first_entered.wait(1))
            second.start()
            self.assertFalse(second_entered.wait(0.05))
        finally:
            release.set()
            first.join(2)
            if second.ident is not None:
                second.join(2)
        self.assertTrue(second_entered.is_set())


if __name__ == "__main__":
    unittest.main()
