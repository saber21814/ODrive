import struct
import subprocess
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from open_loop_link import OpenCommand
from rh_transport import CommandRejected, ProtocolError
from usb_provision import (
    BENCH_STATUS_COMMAND, BOARD_V13, _requested_parameters, _save_connected_board,
    adopt_board_rl, discover_usb_boards, save_usb_board, verify_tcp_board,
)


SERIAL = "339339703335"
PAIR = _requested_parameters(None, 1.4220, 1.0739)[1:3]
NO_BUS_CHANGES = (None, None, None)
REGEN_DEFAULT = struct.unpack("<f", struct.pack("<f", -0.01))[0]
REGEN_PRESET = struct.unpack("<f", struct.pack("<f", -0.1))[0]


class UsbLost(Exception):
    pass


class Clock:
    def __init__(self):
        self.now = 0.0

    def __call__(self):
        return self.now

    def sleep(self, seconds):
        self.now += seconds


class MotorConfig(SimpleNamespace):
    def __setattr__(self, key, value):
        super().__setattr__(key, value)
        self.writes.append((key, value))
        if key == "pre_calibrated" and value:
            self.motor.is_calibrated = True


def fake_board(*, serial=SERIAL, slot=0, loaded=0, rl=(0.0, 0.0), limits=(8.0, 0.0),
               uptime=1800, pwm=False, save_result=True, direction=0, pre_calibrated=False,
               regen=REGEN_DEFAULT, brake=(2.0, False), brake_armed=False):
    motor = SimpleNamespace(is_armed=pwm, is_calibrated=pre_calibrated)
    motor.config = MotorConfig(phase_resistance=rl[0], phase_inductance=rl[1],
                               pre_calibrated=pre_calibrated, current_control_bandwidth=1000.0,
                               writes=[], motor=motor)
    encoder = SimpleNamespace(config=SimpleNamespace(direction=direction))
    axis = SimpleNamespace(current_state=1, requested_state=0, motor=motor, encoder=encoder)
    rehab = SimpleNamespace(
        board_revision=BOARD_V13, network_slot=slot, network_link=0, owner=0, network_state=0,
        network_last_error=0, uptime_ms=uptime, set_network_slot=Mock(return_value=True),
    )
    return SimpleNamespace(
        serial_number=int(serial, 16), user_config_loaded=loaded, axis0=axis, rehab=rehab,
        config=SimpleNamespace(dc_bus_undervoltage_trip_level=limits[0], dc_bus_overvoltage_trip_level=limits[1],
                               dc_max_negative_current=regen, brake_resistance=brake[0],
                               enable_brake_resistor=brake[1]),
        brake_resistor_armed=brake_armed,
        vbus_voltage=3.5, error=0x300, save_configuration=Mock(return_value=save_result),
        clear_errors=Mock(),
    )


class UsbProvisionTest(unittest.TestCase):
    def setUp(self):
        self.clock = Clock()

    def provision(self, initial, parameters, replacement=None, *, adopted_rl=None, brake=None):
        return _save_connected_board(
            initial, SERIAL, parameters, lambda _timeout: replacement, UsbLost,
            clock=self.clock, sleep=self.clock.sleep, adopted_rl=adopted_rl, brake=brake,
        )

    @patch("usb_provision._worker")
    def test_brake_accepts_only_valid_resistance_and_explicit_enable_state(self, worker):
        for resistance, enabled in ((None, True), (20, None), (20, 1), (0, False), (True, False),
                                    (float("nan"), True), (float("inf"), True), (1e-50, True)):
            with self.subTest(resistance=resistance, enabled=enabled), self.assertRaises(ValueError):
                save_usb_board(SERIAL, brake_resistance_ohm=resistance, brake_enabled=enabled)
        worker.assert_not_called()
        save_usb_board(SERIAL, brake_resistance_ohm=20, brake_enabled=False)
        self.assertEqual(worker.call_args.args[2], {"parameters": (None,) * 6, "brake": (20.0, False)})

    def test_brake_only_save_checks_confirmed_configuration_after_reboot(self):
        class Config(SimpleNamespace):
            def __setattr__(self, field, value):
                writes.append((field, value))
                super().__setattr__(field, value)

        writes = []
        initial = fake_board(slot=4, loaded=15184, limits=(8.0, 28.0), rl=PAIR)
        initial.config = Config(**vars(initial.config))
        replacement = fake_board(slot=4, loaded=15184, limits=(8.0, 28.0), rl=PAIR, uptime=10,
                                 brake=(20.0, True), brake_armed=True)
        result = self.provision(initial, (None,) * 6, replacement, brake=(20.0, True))
        self.assertEqual(writes, [("brake_resistance", 20.0), ("enable_brake_resistor", True)])
        self.assertEqual((result["brake_resistance_ohm"], result["brake_enabled"], result["brake_armed"]),
                         (20.0, True, True))
        self.assertEqual(result["negative_current_a"], REGEN_DEFAULT)
        initial.rehab.set_network_slot.assert_called_once_with(4)
        initial.save_configuration.assert_called_once_with()
        initial.clear_errors.assert_not_called()

    def test_brake_resistance_write_rejection_does_not_enable_brake(self):
        class Config(SimpleNamespace):
            def __setattr__(self, field, value):
                if field != "brake_resistance":
                    super().__setattr__(field, value)

        initial = fake_board()
        initial.config = Config(**vars(initial.config))
        with self.assertRaisesRegex(RuntimeError, "制动电阻阻值与 RAM 回读不一致"):
            self.provision(initial, (None,) * 6, brake=(20.0, True))
        self.assertFalse(initial.config.enable_brake_resistor)
        initial.save_configuration.assert_not_called()

    def test_brake_restores_both_values_on_save_rejection(self):
        initial = fake_board(loaded=15184, brake=(2.0, False), save_result=False)
        with self.assertRaisesRegex(RuntimeError, "RAM 临时改动已撤回"):
            self.provision(initial, (None,) * 6, brake=(20.0, True))
        self.assertEqual((initial.config.brake_resistance, initial.config.enable_brake_resistor), (2.0, False))
        initial.save_configuration.assert_called_once_with()

    def test_brake_requires_matching_boot_readback(self):
        for returned in ((2.0, True), (20.0, False)):
            with self.subTest(returned=returned):
                initial = fake_board(loaded=15184)
                replacement = fake_board(loaded=15184, uptime=10, brake=returned)
                with self.assertRaisesRegex(RuntimeError, "重启后的制动电阻配置"):
                    self.provision(initial, (None,) * 6, replacement, brake=(20.0, True))

    def test_regen_only_saves_and_verifies_readback_in_usb_only_mode(self):
        initial = fake_board(slot=6, loaded=15184, rl=PAIR, limits=(8.0, 28.0))
        replacement = fake_board(slot=6, loaded=15184, rl=PAIR, limits=(8.0, 28.0), uptime=10, regen=REGEN_PRESET)
        parameters = _requested_parameters(None, None, None, negative_current_a=-0.1)
        result = self.provision(initial, parameters, replacement)
        self.assertEqual(result["negative_current_a"], REGEN_PRESET)
        self.assertEqual((result["undervoltage_v"], result["overvoltage_v"]), (8.0, 28.0))
        self.assertEqual(result["slot"], 6)
        self.assertEqual(initial.axis0.motor.config.writes, [])
        self.assertFalse(initial.config.enable_brake_resistor)
        initial.save_configuration.assert_called_once_with()
        initial.clear_errors.assert_not_called()

    def test_regen_returned_to_prior_value_when_save_is_rejected(self):
        initial = fake_board(save_result=False)
        parameters = _requested_parameters(None, None, None, negative_current_a=-0.1)
        with self.assertRaisesRegex(RuntimeError, "RAM 临时改动已撤回"):
            self.provision(initial, parameters)
        self.assertEqual(initial.config.dc_max_negative_current, REGEN_DEFAULT)
        initial.save_configuration.assert_called_once_with()

    def test_regen_boot_mismatch_is_not_reported_as_saved(self):
        initial = fake_board()
        replacement = fake_board(loaded=15184, uptime=10)
        parameters = _requested_parameters(None, None, None, negative_current_a=-0.1)
        with self.assertRaisesRegex(RuntimeError, "重启后的母线回生电流下限"):
            self.provision(initial, parameters, replacement)
        initial.save_configuration.assert_called_once_with()

    def test_regen_rejects_positive_nonfinite_and_unrepresentable_values(self):
        for value in (0.1, True, float("nan"), float("inf"), float("-inf"), -1e50, -1e-60):
            with self.subTest(value=value), self.assertRaisesRegex(ValueError, "回生电流下限"):
                _requested_parameters(None, None, None, negative_current_a=value)
        self.assertEqual(_requested_parameters(None, None, None, negative_current_a=0)[-1], 0.0)

    def test_adopt_board_rl_preserves_rl_bus_and_channel(self):
        for direction, expected in ((0, 1), (-1, -1)):
            with self.subTest(direction=direction):
                initial = fake_board(slot=4, loaded=15184, limits=(8.0, 28.0), rl=PAIR, direction=direction)
                replacement = fake_board(slot=4, loaded=15184, limits=(8.0, 28.0), rl=PAIR, uptime=10,
                                         direction=expected, pre_calibrated=True)
                result = self.provision(initial, (None,) * 6, replacement, adopted_rl=PAIR)
                self.assertEqual(result["direction"], expected)
                self.assertTrue(result["calibrated"])
                self.assertTrue(result["pre_calibrated"])
                self.assertEqual(initial.axis0.motor.config.writes, [("pre_calibrated", True)])
                self.assertEqual(initial.axis0.requested_state, 0)
                initial.rehab.set_network_slot.assert_called_once_with(4)
                initial.save_configuration.assert_called_once_with()
                initial.clear_errors.assert_not_called()

    def test_adopt_rejects_invalid_or_changed_board_rl_before_writing(self):
        for actual, text in (((0.0, PAIR[1]), "有限正数"), ((float("nan"), PAIR[1]), "有限正数"),
                             ((2.0, PAIR[1]), "与确认值不同")):
            with self.subTest(actual=actual):
                initial = fake_board(rl=actual)
                with self.assertRaisesRegex(RuntimeError, text):
                    self.provision(initial, (None,) * 6, adopted_rl=PAIR)
                self.assertEqual(initial.axis0.motor.config.writes, [])
                initial.rehab.set_network_slot.assert_not_called()
                initial.save_configuration.assert_not_called()

    def test_adopt_explicit_save_rejection_reports_latched_runtime_flag(self):
        initial = fake_board(rl=PAIR, save_result=False)
        with self.assertRaisesRegex(RuntimeError, "RAM 恢复未确认，请重启"):
            self.provision(initial, (None,) * 6, adopted_rl=PAIR)
        self.assertFalse(initial.axis0.motor.config.pre_calibrated)
        self.assertTrue(initial.axis0.motor.is_calibrated)
        self.assertEqual(initial.axis0.encoder.config.direction, 0)
        initial.save_configuration.assert_called_once_with()

    def test_adopt_requires_boot_readback_of_both_flags_and_direction(self):
        for direction, persisted, runtime in ((0, True, True), (1, False, True), (1, True, False)):
            with self.subTest(direction=direction, persisted=persisted, runtime=runtime):
                initial = fake_board(rl=PAIR)
                replacement = fake_board(rl=PAIR, loaded=15184, uptime=10, direction=direction,
                                         pre_calibrated=persisted)
                replacement.axis0.motor.is_calibrated = runtime
                with self.assertRaisesRegex(RuntimeError, "重启后的方向或校准标志"):
                    self.provision(initial, (None,) * 6, replacement, adopted_rl=PAIR)
                initial.save_configuration.assert_called_once_with()

    @patch("usb_provision._worker")
    def test_adopt_uses_a_separate_operation_with_confirmed_rl(self, worker):
        adopt_board_rl(SERIAL, expected_resistance_ohm=1.4220, expected_inductance_mh=1.0739)
        self.assertEqual(worker.call_args.args[2], {"adopt_rl": PAIR})
        with self.assertRaises(ValueError):
            adopt_board_rl(SERIAL, expected_resistance_ohm=0, expected_inductance_mh=1.0739)
        self.assertEqual(worker.call_count, 1)

    @patch("usb_provision._tools_path", return_value="fixture-tools")
    @patch("usb_provision.subprocess.run", side_effect=subprocess.TimeoutExpired("fixture", 19.0))
    def test_adopt_worker_timeout_tells_operator_to_restart_the_board(self, runner, _tools):
        with self.assertRaisesRegex(RuntimeError, "请重启板卡并重新读取"):
            adopt_board_rl(SERIAL, expected_resistance_ohm=1.4220, expected_inductance_mh=1.0739)
        runner.assert_called_once()

    def test_empty_nvm_usb_only_saves_slot_and_rl_once_after_loss(self):
        initial = fake_board()
        initial.save_configuration.side_effect = UsbLost
        replacement = fake_board(slot=6, loaded=15184, rl=PAIR, limits=(8.0, 28.0), uptime=200)
        self.clock.now = 0.8
        result = self.provision(initial, (6, *PAIR, 8.0, 28.0, None), replacement)
        self.assertEqual(result["slot"], 6)
        self.assertEqual(result["config_loaded"], 15184)
        self.assertEqual(result["resistance_ohm"], PAIR[0])
        self.assertTrue(result["save_performed"])
        self.assertAlmostEqual(result["inductance_mh"], 1.0739)
        self.assertAlmostEqual(result["voltage"], 3.5)
        self.assertEqual((result["undervoltage_v"], result["overvoltage_v"]), (8.0, 28.0))
        self.assertFalse(result["pre_calibrated"])
        self.assertFalse(result["pwm_enabled"])
        self.assertEqual(initial.axis0.motor.config.phase_inductance, PAIR[1])
        initial.rehab.set_network_slot.assert_called_once_with(6)
        initial.save_configuration.assert_called_once_with()
        initial.clear_errors.assert_not_called()

    def test_overvoltage_only_repairs_zero_at_usb_voltage(self):
        initial = fake_board(slot=3, loaded=15184, rl=PAIR)
        replacement = fake_board(slot=3, loaded=15184, rl=PAIR, limits=(8.0, 28.0), uptime=10)
        parameters = _requested_parameters(None, None, None, overvoltage_v=28.0)
        result = self.provision(initial, parameters, replacement)
        self.assertEqual((result["undervoltage_v"], result["overvoltage_v"]), (8.0, 28.0))
        self.assertEqual(result["slot"], 3)
        self.assertTrue(result["save_performed"])
        self.assertEqual(initial.config.dc_bus_undervoltage_trip_level, 8.0)
        self.assertEqual(initial.config.dc_bus_overvoltage_trip_level, 28.0)
        self.assertEqual(initial.axis0.motor.config.phase_resistance, PAIR[0])
        self.assertEqual(initial.axis0.motor.config.phase_inductance, PAIR[1])
        initial.save_configuration.assert_called_once_with()
        initial.clear_errors.assert_not_called()

    def test_matching_threshold_still_saves_then_reads_boot_config(self):
        initial = fake_board(limits=(8.0, 28.0), loaded=15184)
        replacement = fake_board(limits=(8.0, 28.0), loaded=15184, uptime=10)
        result = self.provision(initial, (None, None, None, None, 28.0, None), replacement)
        self.assertTrue(result["save_performed"])
        initial.save_configuration.assert_called_once_with()

    def test_undervoltage_only_checks_fresh_upper_threshold(self):
        initial = fake_board(slot=4, loaded=15184)
        parameters = _requested_parameters(None, None, None, undervoltage_v=7.0)
        with self.assertRaisesRegex(ValueError, "欠压 < 过压"):
            self.provision(initial, parameters)
        self.assertEqual(initial.config.dc_bus_undervoltage_trip_level, 8.0)
        initial.rehab.set_network_slot.assert_not_called()
        initial.save_configuration.assert_not_called()
        initial.config.dc_bus_overvoltage_trip_level = 28.0
        replacement = fake_board(slot=4, loaded=15184, limits=(7.0, 28.0), uptime=10)
        result = self.provision(initial, parameters, replacement)
        self.assertEqual((result["undervoltage_v"], result["overvoltage_v"]), (7.0, 28.0))

    def test_overvoltage_readback_requires_both_limits_to_match(self):
        for limits in ((6.0, 28.0), (8.0, 0.0)):
            with self.subTest(limits=limits):
                initial = fake_board()
                replacement = fake_board(loaded=15184, limits=limits, uptime=10)
                with self.assertRaisesRegex(RuntimeError, "重启后的欠压或过压阈值"):
                    self.provision(initial, (None, None, None, None, 28.0, None), replacement)
                initial.save_configuration.assert_called_once_with()

    def test_refused_ram_write_restores_first_threshold(self):
        class BoardWithReadOnlyOvervoltage(SimpleNamespace):
            def __setattr__(self, key, value):
                if key != "dc_bus_overvoltage_trip_level":
                    super().__setattr__(key, value)

        initial = fake_board(limits=(7.0, 20.0))
        initial.config = BoardWithReadOnlyOvervoltage(**vars(initial.config))
        with self.assertRaisesRegex(RuntimeError, "与 RAM 回读不一致"):
            self.provision(initial, (None, None, None, 8.0, 28.0, None))
        self.assertEqual(initial.config.dc_bus_undervoltage_trip_level, 7.0)
        initial.save_configuration.assert_not_called()

    def test_r_l_already_matching_ram_still_needs_real_reboot(self):
        initial = fake_board(slot=4, loaded=15184, rl=PAIR, uptime=4000)
        initial.rehab.pending_slot = 5

        def set_slot(slot):
            initial.rehab.pending_slot = slot
            return True

        initial.rehab.set_network_slot.side_effect = set_slot
        replacement = fake_board(slot=4, loaded=15184, rl=PAIR, uptime=10)
        result = self.provision(initial, (None, *PAIR, *NO_BUS_CHANGES), replacement)
        self.assertEqual(result["slot"], 4)
        self.assertEqual(initial.rehab.pending_slot, 4)
        initial.save_configuration.assert_called_once_with()
        initial.rehab.set_network_slot.assert_called_once_with(4)

    def test_slot_only_already_configured_is_noop(self):
        initial = fake_board(slot=6, loaded=15184)
        result = self.provision(initial, (6, None, None, *NO_BUS_CHANGES))
        self.assertEqual(result["slot"], 6)
        self.assertFalse(result["save_performed"])
        initial.rehab.set_network_slot.assert_not_called()
        initial.save_configuration.assert_not_called()

    def test_stale_object_or_new_fibre_route_with_continuous_uptime_does_not_confirm(self):
        for starting_uptime, reenumerated in ((5000, False), (0xFFFFFF00, True)):
            with self.subTest(reenumerated=reenumerated):
                clock = Clock()
                initial = fake_board(slot=5, loaded=15184, rl=PAIR, uptime=starting_uptime)
                replacement = fake_board(slot=5, loaded=15184, rl=PAIR) if reenumerated else initial

                def reconnect(_timeout):
                    replacement.rehab.uptime_ms = (starting_uptime + int(clock.now * 1000)) & 0xFFFFFFFF
                    return replacement

                with self.assertRaisesRegex(RuntimeError, "保存未确认"):
                    _save_connected_board(initial, SERIAL, (None, *PAIR, *NO_BUS_CHANGES), reconnect, UsbLost,
                                          clock=clock, sleep=clock.sleep)
                initial.save_configuration.assert_called_once_with()

    def test_boot_without_written_nvm_or_expected_rl_reports_unconfirmed(self):
        for loaded, rl in ((0, PAIR), (15184, (0.0, 0.0))):
            with self.subTest(loaded=loaded, rl=rl):
                initial = fake_board(slot=6, loaded=15184)
                replacement = fake_board(slot=6, loaded=loaded, rl=rl, uptime=10)
                with self.assertRaisesRegex(RuntimeError, "保存未确认"):
                    self.provision(initial, (None, *PAIR, *NO_BUS_CHANGES), replacement)
                initial.save_configuration.assert_called_once_with()

    def test_identity_armed_or_owned_stops_before_writing(self):
        boards = [fake_board(serial="2065378F4247"), fake_board(pwm=True), fake_board(), fake_board()]
        boards[-2].rehab.owner = 1
        boards[-1].axis0.requested_state = 9
        for board in boards:
            with self.subTest(board=board), self.assertRaises(RuntimeError):
                self.provision(board, (6, *PAIR, 8.0, 28.0, None))
            self.assertEqual(board.config.dc_bus_overvoltage_trip_level, 0.0)
            board.rehab.set_network_slot.assert_not_called()
            board.save_configuration.assert_not_called()

    def test_declined_slot_restores_temporary_rl_and_skips_save(self):
        initial = fake_board()
        initial.rehab.set_network_slot.return_value = False
        with self.assertRaisesRegex(RuntimeError, "拒绝写入网口"):
            self.provision(initial, (6, *PAIR, 8.0, 28.0, None))
        conf = initial.axis0.motor.config
        self.assertEqual((conf.phase_resistance, conf.phase_inductance), (0.0, 0.0))
        self.assertEqual(initial.config.dc_bus_overvoltage_trip_level, 0.0)
        initial.save_configuration.assert_not_called()

    def test_declined_save_is_never_repeated(self):
        initial = fake_board(limits=(7.0, 0.0), save_result=False)
        with self.assertRaisesRegex(RuntimeError, "RAM 临时改动已撤回"):
            self.provision(initial, (6, *PAIR, 8.0, 28.0, None))
        initial.save_configuration.assert_called_once_with()
        self.assertEqual([call.args[0] for call in initial.rehab.set_network_slot.call_args_list], [6, 0])
        self.assertEqual(initial.axis0.motor.config.phase_resistance, 0.0)
        self.assertEqual(initial.axis0.motor.config.phase_inductance, 0.0)
        self.assertEqual(initial.config.dc_bus_undervoltage_trip_level, 7.0)
        self.assertEqual(initial.config.dc_bus_overvoltage_trip_level, 0.0)

    def test_nonfinite_current_gains_fail_before_r_l_is_written(self):
        initial = fake_board()
        parameters = _requested_parameters(6, 1.422, 1e-40)
        with self.assertRaisesRegex(RuntimeError, "电流环增益"):
            self.provision(initial, parameters)
        self.assertEqual(initial.axis0.motor.config.phase_inductance, 0.0)
        initial.rehab.set_network_slot.assert_not_called()
        initial.save_configuration.assert_not_called()

    def test_rl_values_are_validated_and_converted(self):
        for slot, resistance, inductance in ((None, None, None), (7, 1, 1), (True, 1, 1), (3, 1, None),
                                            (None, float("inf"), 1), (None, 1, -1), (None, True, 1),
                                            (None, 1, 1e-60)):
            with self.subTest(slot=slot, resistance=resistance, inductance=inductance), self.assertRaises(ValueError):
                _requested_parameters(slot, resistance, inductance)
        slot, resistance, inductance, low, high, regen = _requested_parameters(None, 1.422, 1.0739)
        self.assertIsNone(slot)
        self.assertEqual((low, high, regen), NO_BUS_CHANGES)
        self.assertEqual(resistance, struct.unpack("<f", struct.pack("<f", 1.422))[0])
        self.assertEqual(inductance, struct.unpack("<f", struct.pack("<f", 0.0010739))[0])

    def test_threshold_values_use_board_float_precision(self):
        for low, high in ((None, 0), (None, True), (None, float("nan")), (None, float("inf")),
                          (None, 1e50), (None, 1e-60), (-1.0, 28.0), (28.0, 8.0), (8.0, 8.0 + 1e-8)):
            with self.subTest(low=low, high=high), self.assertRaisesRegex(ValueError, "阈值"):
                _requested_parameters(None, None, None, undervoltage_v=low, overvoltage_v=high)
        result = _requested_parameters(None, None, None, overvoltage_v=28.1)
        self.assertEqual(result, (None, None, None, None, struct.unpack("<f", struct.pack("<f", 28.1))[0], None))

    @patch("usb_provision.usb_drivers", return_value=(None, None))
    @patch("usb_provision.usb_ports")
    def test_usb_list_refuses_ambiguous_serial(self, usb_ports, _drivers):
        usb_ports.return_value = {SERIAL: ["COM1", "COM2"]}
        with self.assertRaisesRegex(RuntimeError, "序列号冲突"):
            discover_usb_boards()
        usb_ports.return_value = {SERIAL: ["COM1"], "2065378F4247": ["COM3"]}
        self.assertEqual(discover_usb_boards(), ("2065378F4247", SERIAL))

    @patch("usb_provision.EthernetClient")
    def test_tcp_uses_verified_identity_and_only_reads_status(self, factory):
        response = [0] * 22
        response[0], response[1], response[2], response[12], response[16] = BOARD_V13, 6, 1, 3.49, 2
        client = factory.return_value
        client.request.side_effect = [response] * 10 + [CommandRejected(6)]
        state = verify_tcp_board(SERIAL, 6)
        self.assertEqual((factory.call_args.args[0].slot, factory.call_args.args[0].serial), (6, SERIAL))
        self.assertEqual(factory.call_args.args[1], ("192.168.11.26", 39400))
        client.connect.assert_called_once_with()
        client.close.assert_called_once_with()
        self.assertEqual([call.args[0] for call in client.request.call_args_list],
                         [BENCH_STATUS_COMMAND] * 10 + [OpenCommand.STATUS])
        self.assertFalse(state["open_loop_supported"])
        self.assertEqual(state["samples"], 10)
        self.assertFalse(state["pwm_enabled"])
        self.assertEqual(state["fault"], "0x2")

    @patch("usb_provision.EthernetClient")
    def test_tcp_identity_failure_does_not_read_board(self, factory):
        client = factory.return_value
        client.connect.side_effect = ProtocolError("板卡身份不匹配")
        with self.assertRaisesRegex(RuntimeError, "身份不匹配"):
            verify_tcp_board(SERIAL, 6)
        client.request.assert_not_called()
        client.close.assert_called_once_with()


    @patch("usb_provision.EthernetClient")
    def test_tcp_rejects_armed_sample_even_if_following_samples_are_idle(self, factory):
        idle = [0] * 22
        idle[:3] = BOARD_V13, 6, 1
        armed = idle.copy()
        armed[4] = 1
        client = factory.return_value
        client.request.side_effect = [idle] * 4 + [armed] + [idle] * 5
        with self.assertRaisesRegex(RuntimeError, "PWM 关闭"):
            verify_tcp_board(SERIAL, 6)
        self.assertEqual(client.request.call_count, 5)
