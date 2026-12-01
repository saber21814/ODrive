import unittest

from single_rod_panel import apply_verified_settings, make_single_profile


class SingleRodProfileTests(unittest.TestCase):
    def test_first_trial_and_reverse(self):
        self.assertEqual(make_single_profile(1, 25, 20, 10, 1, 1), ((25, 20, 10, 1, 1), 3250))
        self.assertEqual(make_single_profile(-1, 25, 20, 10, 1, 1), ((-25, -20, 10, 1, 1), 3250))

    def test_project_limits_and_board_time(self):
        row, duration = make_single_profile(1, "6000", "450", "25", "1", "1")
        self.assertEqual(row[:2], (6000, 450))
        self.assertGreater(duration, 20000)
        for args in ((1, 6001, 1, 10, 1, 1), (1, 2, 451, 10, 1, 1), (1, 6000, 1, 10, 1, 1),
                     (1, 1, "nan", 10, 1, 1), (1, 1, 2, 0, 1, 1), (1, 1, 2, 10, 1, 1e-40)):
            with self.subTest(args=args), self.assertRaises(ValueError):
                make_single_profile(*args)

    def test_record_uses_signed_travel_and_updates_only_matching_serial(self):
        serial = "000000000002"
        settings = {"boards": [{"slot": 1, "serial": "000000000001"}, {"slot": 2, "serial": serial}],
                    "rl_reference_by_serial": {serial: {"source_serial": "000000000001"}}}
        actual = apply_verified_settings(settings, serial, -25, "回缩", 1.0, 1.0)
        self.assertEqual(actual["boards"][1], {"slot": 2, "serial": serial, "extend_sign": 1,
                                               "current_a": 1.0, "ramp_s": 1.0})
        self.assertEqual(actual["boards"][0], settings["boards"][0])
        self.assertEqual(actual["rl_reference_by_serial"], settings["rl_reference_by_serial"])
        self.assertNotIn("extend_sign", settings["boards"][1])
        for target, travel, observed in ((serial, -25, "未确认"), (serial, 0, "伸出"), ("000000000003", 25, "伸出")):
            with self.assertRaises(ValueError):
                apply_verified_settings(settings, target, travel, observed, 1.0, 1.0)
