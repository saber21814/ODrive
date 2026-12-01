import unittest

from provision_profiles import bind_slot, check_slot, historical_profile, registered_slot


class ProvisionProfilesTests(unittest.TestCase):
    def setUp(self):
        self.serial = "2065378F4247"
        self.other = "339339703335"
        self.settings = {"boards": [{"slot": slot, "serial": self.serial if slot == 2 else ""}
                                    for slot in range(1, 7)],
                         "rl_reference_by_serial": {
                             self.other: dict(resistance_ohm=1.422, inductance_mh=1.0739,
                                              source_serial=self.serial, status="已指定参考值")}}

    def test_profile_is_specific_to_the_target_serial(self):
        profile = historical_profile(self.settings, self.other.lower())
        self.assertEqual((profile["resistance_ohm"], profile["inductance_mh"], profile["source_serial"]),
                         (1.422, 1.0739, self.serial))
        self.assertIsNone(historical_profile(self.settings, self.serial))

    def test_invalid_rl_is_not_offered_as_preset(self):
        self.settings["rl_reference_by_serial"][self.other]["inductance_mh"] = "NaN"
        self.assertIsNone(historical_profile(self.settings, self.other))

    def test_existing_serial_on_a_different_slot_or_occupied_slot_is_rejected(self):
        self.assertEqual(registered_slot(self.settings, self.serial), 2)
        check_slot(self.settings, self.serial, 2)
        for serial, slot in ((self.serial, 4), (self.other, 2), (self.other, 0), (self.other, True)):
            with self.subTest(serial=serial, slot=slot), self.assertRaises(ValueError):
                check_slot(self.settings, serial, slot)

    def test_bind_only_changes_requested_unoccupied_slot_and_drops_stale_motion_settings(self):
        slot = self.settings["boards"][5]
        slot.update(extend_sign=1, current_a=1, ramp_s=1)
        updated = bind_slot(self.settings, self.other.lower(), 6)
        self.assertEqual(updated["boards"][5], {"slot": 6, "serial": self.other})
        self.assertEqual(updated["boards"][:5], self.settings["boards"][:5])
        self.assertEqual(updated["rl_reference_by_serial"], self.settings["rl_reference_by_serial"])
        self.assertEqual(slot["serial"], "")
