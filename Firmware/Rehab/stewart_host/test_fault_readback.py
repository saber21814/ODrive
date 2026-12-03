import json
import subprocess
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from fault_readback import _read_fibre_board, read_tcp_fault, read_usb_faults, USB_FAULT_TIMEOUT
from rh_transport import ProtocolError
from usb_provision import BENCH_STATUS, BENCH_STATUS_COMMAND, BOARD_V13


SERIAL = "2064378F4247"
SECOND = "339339703335"
BENCH_FIXTURE = (
    BOARD_V13, 6, 1, 0, 0x16, -1, 0, 0, 0, 41, 6, 0x800,
    23.5, 8.0, 28.0, 3.0, 8, 0x40, 0x100000000, 0, 0, 0x8007FF,
)


def mock_board():
    axis = SimpleNamespace(
        current_state=1, requested_state=0, error=0x40, last_drv_fault=0,
        motor=SimpleNamespace(is_armed=False, is_calibrated=True, error=0x1000000,
                              config=SimpleNamespace(current_lim=3.0)),
        encoder=SimpleNamespace(error=0), controller=SimpleNamespace(error=0),
    )
    return SimpleNamespace(
        serial_number=int(SERIAL, 16), axis0=axis, error=8,
        rehab=SimpleNamespace(board_revision=BOARD_V13, gate_ready=True, physical_stop=False,
                              uptime_ms=29, faults=0x800, owner=0),
        config=SimpleNamespace(dc_bus_undervoltage_trip_level=8, dc_bus_overvoltage_trip_level=28,
                               dc_max_negative_current=-0.1, brake_resistance=20, enable_brake_resistor=True),
        vbus_voltage=23.9, ibus=float("nan"), brake_resistor_armed=False, brake_resistor_saturated=True,
        brake_resistor_current=0.0,
    )


class FaultReadbackTest(unittest.TestCase):
    def test_tcp_reuses_client_and_keeps_namespaces(self):
        client = Mock()
        client.request.return_value = BENCH_STATUS.unpack(BENCH_STATUS.pack(*BENCH_FIXTURE))
        report = read_tcp_fault(client, 14.0)
        client.request.assert_called_once_with(BENCH_STATUS_COMMAND, BENCH_STATUS, deadline=14.0)
        client.connect.assert_not_called()
        client.close.assert_not_called()
        self.assertEqual(report["faults"]["platform"], 0x800)
        self.assertEqual(report["faults"]["system"], 8)
        self.assertEqual(report["faults"]["motor"], 0x100000000)
        self.assertEqual(report["faults"]["driver"], 0x8007FF)
        self.assertEqual(report["details"]["voltage_v"], 23.5)
        self.assertEqual(report["details"]["sampled"], "after_stop")
        self.assertTrue(report["details"]["gate_ready"])
        self.assertEqual(report["details"]["direction"], -1)
        self.assertNotIn("ibus_a", report["details"])

    def test_tcp_rejects_wrong_implementation_and_running_axis(self):
        client = Mock()
        for index, value in ((0, 0x1300), (1, 5), (2, 9), (3, 9), (4, 1)):
            with self.subTest(index=index):
                fixture = list(BENCH_FIXTURE)
                fixture[index] = value
                client.request.return_value = fixture
                with self.assertRaises(ProtocolError):
                    read_tcp_fault(client, 14.0)

    def test_fibre_reads_fault_and_brake_without_mutation(self):
        board = mock_board()
        report = _read_fibre_board(board, SERIAL)
        self.assertEqual(report["faults"]["system"], 8)
        self.assertEqual(report["faults"]["motor"], 0x1000000)
        self.assertEqual(report["details"]["uptime_ms"], 29)
        self.assertEqual(report["details"]["brake_resistance_ohm"], 20.0)
        self.assertTrue(report["details"]["brake_saturated"])
        self.assertIsNone(report["details"]["ibus_a"])
        json.dumps(report, allow_nan=False)

    def test_fibre_rejects_wrong_identity_or_motion(self):
        board = mock_board()
        with self.assertRaisesRegex(RuntimeError, "序列号"):
            _read_fibre_board(board, SECOND)
        board.axis0.motor.is_armed = True
        with self.assertRaisesRegex(RuntimeError, "待机"):
            _read_fibre_board(board, SERIAL)

    @patch("usb_provision._tools_path", return_value="fake-tools")
    @patch("fault_readback.subprocess.run")
    def test_usb_timeout_keeps_completed_results(self, runner, _tools):
        record = _read_fibre_board(mock_board(), SERIAL)
        completed = json.dumps({"serial": SERIAL, "result": record}) + "\n"
        runner.side_effect = subprocess.TimeoutExpired("reader", USB_FAULT_TIMEOUT, output=completed.encode())
        results = read_usb_faults([SERIAL, SECOND])
        self.assertEqual(results[SERIAL], record)
        self.assertIn("超时", results[SECOND]["error"])
        self.assertEqual(runner.call_args.kwargs["timeout"], USB_FAULT_TIMEOUT)

    @patch("usb_provision._tools_path", return_value="fake-tools")
    @patch("fault_readback.subprocess.run")
    def test_usb_ignores_unrequested_identity(self, runner, _tools):
        runner.return_value = subprocess.CompletedProcess(
            [], 0, stdout='Fibre discovery\n{"serial":"' + SECOND + '","result":{"faults":{"system":8}}}\n',
            stderr="",
        )
        result = read_usb_faults([SERIAL])
        self.assertNotIn(SECOND, result)
        self.assertIn("error", result[SERIAL])


if __name__ == "__main__":
    unittest.main()
