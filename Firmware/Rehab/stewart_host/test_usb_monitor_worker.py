from contextlib import redirect_stdout
from io import StringIO
import json
import math
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from usb_monitor_worker import BOARD_V13, FibreSampler, main


SERIAL = "2065378F4247"


class ReadOnly(SimpleNamespace):
    def __setattr__(self, name, value):
        raise AssertionError(f"Unexpected USB write: {name}")


def board(*, serial=SERIAL, revision=BOARD_V13):
    config = ReadOnly(phase_resistance=1.422, phase_inductance=0.001074, current_control_bandwidth=200,
                      requested_current_range=40, current_lim=3, current_lim_margin=2)
    control = ReadOnly(Id_setpoint=1, Iq_setpoint=0, Id_measured=0.9, Iq_measured=-0.3)
    motor = ReadOnly(config=config, current_control=control, current_meas_phA=1.2, current_meas_phB=-0.6,
                     current_meas_phC=-0.6, is_armed=True, error=0x1000, effective_current_lim=3,
                     last_error_time=4.125, DC_calib_phB=-1.0, DC_calib_phC=-0.4)
    axis = ReadOnly(motor=motor, current_state=9, error=0x40, last_drv_fault=0)
    platform = ReadOnly(board_revision=revision, network_slot=2, uptime_ms=444)
    power = ReadOnly(enable_brake_resistor=True, brake_resistance=20, dc_bus_undervoltage_trip_level=8,
                     dc_bus_overvoltage_trip_level=28, dc_max_negative_current=-0.1)
    return ReadOnly(serial_number=int(serial, 16), axis0=axis, rehab=platform, config=power,
                    vbus_voltage=23.7, ibus=math.inf, error=0, brake_resistor_armed=False,
                    brake_resistor_saturated=False)


class MonitorWorkerTests(unittest.TestCase):
    def test_matches_serial_and_revision(self):
        with self.assertRaisesRegex(RuntimeError, "序列号"):
            FibreSampler(board(serial="000000000001"), SERIAL)
        with self.assertRaisesRegex(RuntimeError, "板型"):
            FibreSampler(board(revision=0x1201), SERIAL)

    def test_reads_metadata_and_live_data_without_writes(self):
        sampler = FibreSampler(board(), SERIAL)
        metadata = sampler.read_static()
        self.assertEqual(metadata["network_slot"], 2)
        self.assertEqual(metadata["inductance_h"], 0.001074)
        self.assertEqual(metadata["current_limit_margin_a"], 2)
        self.assertEqual(metadata["dc_calib_phb_a"], -1)
        self.assertEqual(metadata["brake_resistance_ohm"], 20)
        self.assertIsNone(metadata["dc_calib_pha_a"])
        slow = sampler.read_sample(include_slow=True)
        self.assertTrue(slow["pwm_enabled"])
        self.assertEqual(slow["uptime_ms"], 444)
        self.assertEqual(slow["motor_error"], 0x1000)
        self.assertEqual(slow["id_a"], 0.9)
        self.assertEqual(slow["iq_command_a"], 0)
        self.assertEqual(slow["effective_current_limit_a"], 3)
        self.assertEqual(slow["motor_last_error_time_s"], 4.125)
        self.assertIsNone(slow["ibus_a"])
        self.assertIsNone(slow["brake_command_current_a"])
        self.assertFalse(slow["brake_armed"])
        self.assertEqual(json.loads(json.dumps(slow, allow_nan=False)), slow)
        self.assertNotIn("dc_calib_phb_a", sampler.read_sample(include_slow=False))

    def test_pacer_does_not_catch_up_after_a_slow_read(self):
        sampler = FibreSampler(board(), SERIAL)
        now = 0
        durations = iter((0.012, 0.075, 0.002, 0.001))
        slow_requests = []

        def advance(seconds):
            nonlocal now
            now += seconds

        def read_sample(*, include_slow):
            slow_requests.append(include_slow)
            advance(next(durations))
            return {"ia_a": 1}

        with patch.object(sampler, "read_sample", side_effect=read_sample):
            samples = sampler.samples(clock=lambda: now, sleep=advance)
            received = [next(samples) for _ in range(4)]
        self.assertEqual(slow_requests, [True, False, False, False])
        self.assertEqual([round(row["started_s"], 3) for row in received], [0, 0.05, 0.125, 0.175])
        self.assertEqual([round(row["ended_s"], 3) for row in received], [0.012, 0.125, 0.127, 0.176])

    def test_worker_emits_connection_sample_and_disconnect_error(self):
        sample = {"started_s": 1, "ended_s": 1.01, "ia_a": 1}

        def disconnected(_self):
            yield sample
            raise ConnectionError("USB dropped")

        with patch("usb_monitor_worker._discover", return_value=board()), \
                patch.object(FibreSampler, "samples", disconnected), redirect_stdout(StringIO()) as output:
            self.assertEqual(main(["tools", SERIAL]), 1)
        records = [json.loads(line) for line in output.getvalue().splitlines()]
        self.assertEqual([r["type"] for r in records], ["connected", "sample", "error"])
        self.assertTrue(all(r["serial"] == SERIAL for r in records))
        self.assertEqual(records[1]["sample"], sample)
        self.assertEqual(records[-1]["message"], "USB dropped")


if __name__ == "__main__":
    unittest.main()
