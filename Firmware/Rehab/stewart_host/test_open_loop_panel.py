import tempfile
from pathlib import Path
import unittest

import numpy as np

from open_loop_panel import PRESETS, make_profile, save_settings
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
        with self.assertRaisesRegex(ValueError, "参考高度"):
            make_profile(self.config, self.settings, "横滚", 1, 25)
        platform = Platform(self.config)
        self.settings["open_loop_reference_height_mm"] = float(platform.home.position[2] * 1000)
        signs = np.array([row["extend_sign"] for row in self.settings["boards"]])
        jacobian = platform.jacobian(platform.home)
        for name, axis in PRESETS.items():
            forward, _ = make_profile(self.config, self.settings, name, 1, 50)
            reverse, _ = make_profile(self.config, self.settings, name, -1, 50)
            target, velocity, accel, _, _ = np.array(forward).T
            np.testing.assert_allclose(target * signs, 50 * jacobian[:, axis] / max(abs(jacobian[:, axis])), atol=1e-9)
            np.testing.assert_allclose(velocity, target * 20 / 50)
            np.testing.assert_allclose(accel, abs(target) * 10 / 50)
            np.testing.assert_allclose(np.array(reverse)[:, :2], -np.array(forward)[:, :2])

    def test_duplicate_registration_does_not_replace_old_file(self):
        with tempfile.TemporaryDirectory() as dirname:
            path = Path(dirname) / "boards.json"
            save_settings(path, self.settings)
            saved = path.read_bytes()
            self.settings["boards"][5]["serial"] = self.settings["boards"][0]["serial"]
            with self.assertRaises(ValueError):
                save_settings(path, self.settings)
            self.assertEqual(path.read_bytes(), saved)
