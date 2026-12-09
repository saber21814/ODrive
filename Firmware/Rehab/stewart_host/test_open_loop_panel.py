from copy import deepcopy
import tempfile
from pathlib import Path
import unittest

import numpy as np

from open_loop_link import OpenLoopLink
from open_loop_panel import PRESETS, group_timing, make_profile, save_settings
from stewart_motion import DEFAULT_CONFIG, Platform, load_config


class OpenLoopProfileTests(unittest.TestCase):
    def setUp(self):
        self.config = load_config(DEFAULT_CONFIG)
        self.settings = {"boards": [dict(slot=slot, serial=f"{slot:012X}", extend_sign=(-1)**slot,
                                         current_a=1.0, ramp_s=1.0) for slot in range(1, 7)]}

    def test_symmetric_lift_uses_electrical_directions_and_waits_for_registration(self):
        rows, duration = make_profile(self.config, self.settings, "Z 升降", 1, 25)
        self.assertEqual([row[0] for row in rows], [-25, 25] * 3)
        self.assertEqual([row[1] for row in rows], [-20, 20] * 3)
        self.assertGreaterEqual(duration, 3250)
        self.settings["boards"][-1]["serial"] = ""
        with self.assertRaisesRegex(ValueError, "序列号"):
            make_profile(self.config, self.settings, "Z 升降", 1, 25)

    def test_reference_controls_all_presets_and_preserves_common_profile(self):
        uncalibrated = deepcopy(self.config)
        uncalibrated["calibration"]["home_height_mm"] = None
        with self.assertRaisesRegex(ValueError, "参考高度"):
            make_profile(uncalibrated, self.settings, "横滚", 1, 25)
        platform = Platform(self.config)
        self.settings["open_loop_reference_height_mm"] = float(platform.home.position[2] * 1000)
        signs = np.array([row["extend_sign"] for row in self.settings["boards"]])
        jacobian = platform.jacobian(platform.home)
        for name, axis in PRESETS.items():
            forward, _ = make_profile(self.config, self.settings, name, 1, 50, 200)
            reverse, _ = make_profile(self.config, self.settings, name, -1, 50, 200)
            target, velocity, accel, _, _ = np.array(forward).T
            np.testing.assert_allclose(target * signs, 50 * jacobian[:, axis] / max(abs(jacobian[:, axis])), atol=1e-9)
            np.testing.assert_allclose(velocity, target * 200 / 50)
            np.testing.assert_allclose(accel, abs(target) * 10 / 50)
            np.testing.assert_allclose(np.array(reverse)[:, :2], -np.array(forward)[:, :2])

    def test_custom_profiles_use_board_values_and_report_timing(self):
        for angle, speed, duration, peak in ((100.5, 20, 7025, 20), (5000, 20, 252000, 20),
                                             (5000, 200, 36000, 200), (5000, 450, 32623, 316.227766),
                                             (6000, 450, 35642, 346.410162)):
            with self.subTest(angle=angle, speed=speed):
                rows, timeout = make_profile(self.config, self.settings, "Z 升降", 1, str(angle), str(speed))
                self.assertEqual([row[0] for row in rows], [-angle, angle] * 3)
                self.assertEqual([row[1] for row in rows], [-speed, speed] * 3)
                self.assertEqual(timeout, duration)
                self.assertAlmostEqual(group_timing(rows)[1], peak, places=5)
                self.assertEqual(OpenLoopLink._validate(rows, 6, timeout, "六路"), tuple(rows))

    def test_invalid_entries_and_motion_timeout(self):
        for angle, speed, message in (("", 20, "电角"), ("NaN", 20, "电角"), (-1, 20, "电角"),
                                      (6000.001, 20, "电角"), (100, "nan", "速度"), (100, 0, "速度"),
                                      (100, 450.01, "速度"), (100, "inf", "速度"),
                                      (100, 1e-60, "数值范围"), (5000, 1, "1350 秒")):
            with self.subTest(angle=angle, speed=speed), self.assertRaisesRegex(ValueError, message):
                make_profile(self.config, self.settings, "Z 升降", 1, angle, speed)
        self.settings["boards"][0]["ramp_s"] = 1349.5
        _, duration = make_profile(self.config, self.settings, "Z 升降", 1, 25)
        self.assertEqual(duration, 1350000)

    def test_duplicate_registration_does_not_replace_old_file(self):
        with tempfile.TemporaryDirectory() as dirname:
            path = Path(dirname) / "boards.json"
            save_settings(path, self.settings)
            saved = path.read_bytes()
            self.settings["boards"][5]["serial"] = self.settings["boards"][0]["serial"]
            with self.assertRaises(ValueError):
                save_settings(path, self.settings)
            self.assertEqual(path.read_bytes(), saved)
