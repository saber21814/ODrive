from types import SimpleNamespace
import unittest

from native_faults import clear_board, clear_connected_board


SERIAL = "2065378F4247"


class NativeClearTest(unittest.TestCase):
    def setUp(self):
        motor = SimpleNamespace(is_armed=False, error=8)
        self.axis = SimpleNamespace(current_state=1, requested_state=0, motor=motor, error=0x40,
                                    encoder=SimpleNamespace(error=0), controller=SimpleNamespace(error=0))
        self.rehab = SimpleNamespace(owner=0, physical_stop=0, gate_ready=1, faults=0x800)
        limits = SimpleNamespace(dc_bus_undervoltage_trip_level=8, dc_bus_overvoltage_trip_level=28)
        self.board = SimpleNamespace(serial_number=int(SERIAL, 16), axis0=self.axis, rehab=self.rehab,
                                     vbus_voltage=23.8, config=limits, error=2, clear_errors=self.clear)
        self.calls = 0

    def clear(self):
        self.calls += 1
        self.axis.error = self.axis.motor.error = self.board.error = self.rehab.faults = 0

    def check(self, serial=SERIAL):
        return clear_connected_board(self.board, serial, settle=lambda _: None)

    def test_clear_requires_readback_and_does_not_request_motion(self):
        self.assertIn("清故障已读回", self.check())
        self.assertEqual(self.calls, 1)
        self.assertEqual(self.axis.requested_state, 0)
        self.assertFalse(self.axis.motor.is_armed)

    def test_undervoltage_is_rejected_until_supply_returns(self):
        self.board.vbus_voltage = 3.5
        with self.assertRaisesRegex(RuntimeError, "母线"):
            self.check()
        self.assertEqual(self.calls, 0)
        self.board.vbus_voltage = 24
        self.check()
        self.assertEqual(self.calls, 1)

    def test_wrong_serial_stop_or_busy_rejected(self):
        with self.assertRaisesRegex(RuntimeError, "序列号"):
            self.check("000000000001")
        for obj, attr in ((self.rehab, "physical_stop"), (self.rehab, "owner"),
                          (self.axis, "requested_state"), (self.axis.motor, "is_armed")):
            original = getattr(obj, attr)
            setattr(obj, attr, 1)
            with self.assertRaisesRegex(RuntimeError, "待机"):
                self.check()
            setattr(obj, attr, original)
        self.assertEqual(self.calls, 0)

    def test_rejects_remaining_fault(self):
        self.board.clear_errors = lambda: None
        with self.assertRaisesRegex(RuntimeError, "仍有故障"):
            self.check()

    def test_invalid_configured_repo_is_a_user_error(self):
        with self.assertRaisesRegex(ValueError, "firmware_repo"):
            clear_board(SERIAL, {"path": "drive"})
