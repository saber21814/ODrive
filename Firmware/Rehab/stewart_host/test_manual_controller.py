"""Offline keyboard-command acceptance, state transitions and ownership."""

from copy import deepcopy
import subprocess
import sys
import unittest
from unittest.mock import patch

import numpy as np

from manual_controller import KEYMAP, ManualController, State
from motion_profiles import group_timing
from open_loop_contract import OpenPhase
from stewart_motion import DEFAULT_CONFIG, Platform, load_config


def registration():
    return {"boards": [dict(slot=slot, serial=f"{slot:012X}", extend_sign=(-1)**slot,
                            current_a=(8 + slot) / 8, ramp_s=(4 + slot) / 8) for slot in range(1, 7)]}


class FakeLink:
    def __init__(self, settings, clock):
        self.clock = clock
        self.stamp = clock()
        self.calls = []
        self.wanted = ""
        self.failure = None
        self.refresh = True
        self.error = None
        self.data = dict(state="idle", ready=True, single_ready=False, busy=False, stop_confirmed=True,
                         diagnosing=False, clearing=False, single=None, run_serial="", job_id=None,
                         returning=False, home_marked=False, home_steps=0, home_faulted=False, reason="",
                         boards=[dict(slot=row["slot"], serial=row["serial"], connected=bool(row["serial"]),
                                      read_at_s=self.stamp, connection_generation=1, tick=10,
                                      axis_state=1, armed=False, quiescent=True, eligible=True, fault="",
                                      phase=OpenPhase.IDLE) for row in settings["boards"]])

    def snapshot(self):
        if self.error:
            raise self.error
        if self.refresh:
            for row in self.data["boards"]:
                row["read_at_s"] = self.clock()
            if self.data.get("single"):
                self.data["single"]["read_at_s"] = self.clock()
        return deepcopy(self.data)

    def select_single(self, serial):
        self.calls.append(("select", serial))
        if self.failure == "selection":
            return False
        self.wanted = serial
        self.data.update(single=None, single_ready=False)
        return True

    def reply_selection(self, serial=None):
        serial = serial or self.wanted
        self.data.update(single=deepcopy(next(r for r in self.data["boards"] if r["serial"] == serial)),
                         single_ready=True)

    def _begin(self, serial="", returning=False):
        self.data.update(job_id=(self.data["job_id"] or 0) + 1, busy=True, state="preparing",
                         ready=False, single_ready=False, run_serial=serial, returning=returning)
        return self.data["job_id"]

    def run(self, rows, duration_ms, **labels):
        self.calls.append(("group", rows, duration_ms, labels))
        guard = labels.get("guard")
        if self.failure == "reject" or self.data["busy"] or (guard and not guard.matches(self.data)):
            self.data["reason"] = "底层拒绝"
            return False
        self._begin()
        if self.failure == "raise":
            raise RuntimeError("提交后失去回执")
        return True

    def run_single(self, serial, row, duration_ms, *, check_surroundings=False, guard=None):
        self.calls.append(("single", serial, row, duration_ms, check_surroundings))
        if self.failure == "reject" or (guard and not guard.matches(self.data)):
            return None
        self.data.update(home_marked=False, home_steps=0)
        return self._begin(serial)

    def stop(self):
        self.calls.append(("stop",))

    def close(self):
        self.calls.append(("close",))

    def mark_home(self, *, guard=None):
        self.calls.append(("mark",))
        if guard and not guard.matches(self.data):
            return False
        self.data.update(home_marked=True, home_steps=0, home_faulted=False)
        return True

    def return_home(self, *, guard=None):
        self.calls.append(("return",))
        if guard and not guard.matches(self.data):
            return False
        self._begin(returning=True)
        return True

    def finish(self, state="complete", *, confirmed=True):
        self.data.update(busy=not confirmed, ready=confirmed, state=state, stop_confirmed=confirmed)
        if self.wanted and confirmed:
            self.reply_selection()

    def count(self, command):
        return sum(call[0] == command for call in self.calls)


class ManualControllerTests(unittest.TestCase):
    def setUp(self):
        self.now = 100.0
        self.config = load_config(DEFAULT_CONFIG)
        self.settings = registration()
        platform = self.platform = Platform(self.config)
        self.settings["open_loop_reference_height_mm"] = float(platform.home.position[2] * 1000)
        self.notices = []
        self.link = FakeLink(self.settings, lambda: self.now)
        self.control = ManualController(self.config, lambda: self.settings, self.notices.append,
                                        clock=lambda: self.now)
        self.control.attach(self.link)
        self.control.set_context(True)

    def arm(self):
        self.assertTrue(self.control.request_confirmation("arm"))
        self.assertTrue(self.control.confirm())

    def joint(self):
        self.assertFalse(self.control.set_mode("J"))
        self.assertEqual(self.control.confirmation.kind, "joint")
        self.assertTrue(self.control.confirm())

    def press(self, key, source=None):
        return self.control.press_action(KEYMAP[self.control.mode].get(key), source=source or key)

    def release(self, key):
        self.control.release_action(source=key)

    def observe(self):
        self.control.observe(self.link)

    def test_all_fourteen_group_shortcuts_follow_reference_jacobian_and_signed_axes(self):
        expected = {
            "P": {"w": (3, -1), "s": (3, 1), "a": (4, -1), "d": (4, 1),
                  "q": (5, 1), "e": (5, -1), "r": (2, 1), "f": (2, -1)},
            "M": {"w": (1, 1), "s": (1, -1), "a": (0, -1), "d": (0, 1),
                  "r": (2, 1), "f": (2, -1)},
        }
        self.arm()
        jacobian = self.platform.jacobian(self.platform.home)
        signs = np.array([row["extend_sign"] for row in self.settings["boards"]])
        for mode, mapping in expected.items():
            self.assertTrue(self.control.set_mode(mode))
            previous = {}
            for key, (axis, direction) in mapping.items():
                with self.subTest(mode=mode, key=key):
                    self.assertTrue(self.press(key))
                    _, rows, timeout, _ = self.link.calls[-1]
                    target, velocity, acceleration, current, ramp = np.array(rows).T
                    desired = jacobian[:, axis] * (direction * 25 / max(abs(jacobian[:, axis])))
                    np.testing.assert_allclose(target * signs, desired, atol=1e-6)
                    np.testing.assert_allclose(velocity, target * 10 / 25, atol=1e-6)
                    np.testing.assert_allclose(acceleration, abs(target) * 10 / 25, atol=1e-6)
                    for board, goal, amps, seconds in zip(self.settings["boards"], target, current, ramp):
                        self.assertEqual((amps, seconds), (board["current_a"], board["ramp_s"]) if goal else (0, 0))
                    if axis in previous:
                        np.testing.assert_array_equal(target, -previous[axis])
                    previous[axis] = target
                    self.assertEqual(self.control.timing[1:], group_timing(rows))
                    self.assertGreater(timeout, 1000 * self.control.timing[1])
                    self.link.finish()
                    self.release(key)
        for key in ("q", "e"):
            self.assertFalse(self.press(key))
            self.release(key)
        self.assertEqual(self.link.count("group"), 14)
        self.assertEqual(self.link.count("stop"), 0)

    def test_controller_import_loads_neither_gui_nor_transports(self):
        result = subprocess.run(
            [sys.executable, "-B", "-c",
             "import sys, manual_controller; "
             "assert {'tkinter', 'open_loop_link', 'rh_transport', 'usb_link'}.isdisjoint(sys.modules)"],
            capture_output=True, timeout=10, text=True)
        self.assertEqual(result.returncode, 0, result.stderr)

    def test_j_selection_is_by_physical_slot_and_waits_for_matching_async_reply(self):
        self.settings["boards"].reverse()
        self.joint()
        self.arm()
        self.assertFalse(self.press("w"))
        self.release("w")
        for slot in range(1, 7):
            self.assertTrue(self.control.select_rod(slot))
            self.assertEqual(self.control.selected_slot, slot)
            self.assertFalse(self.press("w"))
            wrong = slot % 6 + 1
            self.link.reply_selection(f"{wrong:012X}")
            self.release("w")
            self.assertFalse(self.press("s"))
            self.link.reply_selection()
            self.assertFalse(self.press("s"))
            self.release("s")
            for key, direction in (("w", 1), ("s", -1)):
                self.assertTrue(self.press(key))
                _, serial, row, _, isolation = self.link.calls[-1]
                self.assertEqual(serial, f"{slot:012X}")
                self.assertEqual(row[:3], (direction * (-1)**slot * 25, direction * (-1)**slot * 10, 10))
                self.assertTrue(isolation)
                self.assertEqual(self.control.job.number, self.link.data["job_id"])
                self.link.finish()
                self.release(key)
        for key in ("a", "d", "q", "e", "r", "f"):
            self.assertFalse(self.press(key))
            self.release(key)
        self.assertEqual(self.link.count("single"), 12)

    def test_j_unregistered_and_unverified_rod_and_known_peer_problem(self):
        self.settings["boards"][5]["serial"] = ""
        self.link.data["boards"][5].update(serial="", connected=False)
        self.joint()
        self.arm()
        self.assertFalse(self.control.select_rod(6))
        self.assertTrue(self.control.select_rod(1))
        self.link.reply_selection()
        self.settings["boards"][0].pop("extend_sign")
        self.assertFalse(self.press("w"))
        self.release("w")
        self.assertIn("伸出符号", self.notices[-1])
        self.settings["boards"][0]["extend_sign"] = -1
        self.link.data["boards"][1].update(fault="0x20")
        self.assertFalse(self.press("w"))
        self.assertFalse(self.control.armed)
        self.assertEqual(self.link.count("single"), 0)

    def test_first_single_confirmation_can_be_cancelled_and_is_reset_for_new_link(self):
        self.assertFalse(self.control.set_mode("J"))
        self.control.cancel_confirmation()
        self.assertEqual(self.control.mode, "P")
        self.joint()
        self.assertTrue(self.control.set_mode("P"))
        self.assertTrue(self.control.set_mode("J"))
        self.control.attach(FakeLink(self.settings, lambda: self.now))
        self.assertFalse(self.control.request_confirmation("arm"))
        self.assertFalse(self.control.set_mode("J"))
        self.assertEqual(self.control.confirmation.kind, "joint")

    def test_repeat_and_natural_completion_require_real_release(self):
        self.arm()
        self.assertTrue(self.press("w"))
        for stage in ("preparing", "scheduled", "running"):
            self.link.data["state"] = stage
            self.observe()
            self.assertEqual(self.control.state, State.ACTIVE)
            self.assertFalse(self.press("w"))
        self.link.finish()
        self.observe()
        self.assertEqual(self.control.state, State.READY)
        self.assertFalse(self.press("w"))
        self.assertFalse(self.control.change_speed(1))
        self.release("w")
        self.assertTrue(self.press("w"))
        self.assertEqual(self.link.count("group"), 2)

    def test_release_during_prepare_or_schedule_or_run_requests_one_stop_and_requires_rearm(self):
        for stage in ("preparing", "scheduled", "running"):
            with self.subTest(stage=stage):
                self.arm()
                self.assertTrue(self.press("w"))
                self.link.data["state"] = stage
                self.release("w")
                self.assertEqual(self.control.state, State.STOPPING)
                self.assertTrue(self.control.interlocked)
                self.assertFalse(self.control.armed)
                stops = self.link.count("stop")
                self.link.finish("stopped", confirmed=False)
                self.observe()
                self.control.stop(disarm=True)
                self.assertEqual(self.link.count("stop"), stops)
                self.assertFalse(self.press("s"))
                self.assertFalse(self.control.request_confirmation("arm"))
                self.link.finish("stopped")
                self.link.data["boards"][0]["armed"] = True
                self.observe()
                self.assertTrue(self.control.interlocked)
                self.now += 0.05
                self.link.data["boards"][0]["armed"] = False
                self.observe()
                self.assertFalse(self.control.interlocked)
                self.assertFalse(self.control.armed)
                self.assertFalse(self.press("s"))
                self.release("s")
        self.assertEqual(self.link.count("group"), 3)
        self.assertEqual(self.link.count("stop"), 3)

    def test_multiple_sources_conflict_even_same_direction_and_do_not_queue(self):
        self.arm()
        self.assertTrue(self.press("r"))
        self.assertFalse(self.press("r", "other-source"))
        self.assertEqual(self.link.count("stop"), 1)
        self.release("r")
        self.link.finish("stopped")
        self.observe()
        self.assertFalse(self.control.request_confirmation("arm"))
        self.release("other-source")
        self.arm()
        self.assertTrue(self.press("w"))
        self.assertFalse(self.press("s"))
        self.assertEqual(self.link.count("stop"), 2)
        self.release("w")
        self.release("s")
        self.assertEqual(self.link.count("group"), 2)

    def test_space_idle_keeps_arm_escape_or_context_loss_disarms(self):
        self.arm()
        self.control.stop()
        self.assertTrue(self.control.armed)
        self.control.stop()
        self.assertEqual(self.link.count("stop"), 1)
        self.control.stop(disarm=True)
        self.assertFalse(self.control.armed)
        self.arm()
        self.assertTrue(self.press("r"))
        self.control.set_context(False)
        self.control.set_context(False)
        self.assertFalse(self.control.holding)
        self.assertFalse(self.control.armed)
        self.assertEqual(self.link.count("stop"), 2)
        self.assertFalse(self.press("r"))

    def test_speed_amplitude_and_mode_can_change_only_at_rest(self):
        self.assertEqual((self.control.mode, self.control.speed, self.control.amplitude), ("P", 10, 25))
        self.arm()
        self.assertTrue(self.control.change_speed(-1))
        self.assertEqual(self.control.speed, 10)
        for _ in range(3):
            self.assertTrue(self.control.change_speed(1))
        self.assertEqual(self.control.speed, 30)
        self.assertFalse(self.control.set_amplitude(60))
        self.assertTrue(self.control.set_amplitude(80))
        self.assertTrue(self.press("r"))
        self.assertFalse(self.control.set_mode("M"))
        self.assertFalse(self.control.set_amplitude(25))
        self.assertFalse(self.control.change_speed(-1))
        self.assertEqual((self.control.mode, self.control.speed, self.control.amplitude), ("P", 30, 80))

    def test_stale_missing_faulty_and_reconnected_board_readbacks_disarm(self):
        changes = (
            lambda: setattr(self.link, "refresh", False),
            lambda: self.link.data.pop("stop_confirmed"),
            lambda: self.link.data.pop("ready"),
            lambda: self.link.data["boards"][0].update(fault="0x20"),
            lambda: self.link.data["boards"][0].update(connected=False),
            lambda: self.link.data["boards"][0].update(connection_generation=2),
        )
        for change in changes:
            with self.subTest(change=change):
                saved = self.link.snapshot()
                self.arm()
                change()
                self.now += 0.30
                self.assertFalse(self.press("r"))
                self.assertFalse(self.control.armed)
                self.link.data = saved
                self.link.refresh = True
                self.release("r")
                self.observe()
                self.assertFalse(self.control.armed)
        self.assertEqual(self.link.count("group"), 0)

    def test_active_snapshot_exception_disarms_and_stops_once(self):
        self.arm()
        self.assertTrue(self.press("r"))
        self.link.error = OSError("no snapshot")
        self.observe()
        self.observe()
        self.assertEqual(self.link.count("stop"), 1)
        self.assertFalse(self.control.armed)
        self.assertTrue(self.control.interlocked)

    def test_rejected_or_exceptional_submissions_never_retry(self):
        self.arm()
        self.link.failure = "reject"
        self.assertFalse(self.press("r"))
        self.assertFalse(self.press("r"))
        self.release("r")
        self.assertEqual(self.link.count("group"), 1)
        self.assertIn("底层拒绝", self.notices[-1])
        self.link.failure = "raise"
        self.assertFalse(self.press("r"))
        self.assertEqual(self.link.count("stop"), 1)
        self.assertTrue(self.control.interlocked)
        self.assertFalse(self.control.armed)

    def test_run_single_none_and_select_false_are_handled_without_changing_selection(self):
        self.joint()
        self.arm()
        self.assertTrue(self.control.select_rod(1))
        self.link.reply_selection()
        self.link.failure = "selection"
        self.assertFalse(self.control.select_rod(2))
        self.assertEqual(self.control.selected_slot, 1)
        self.link.failure = "reject"
        self.assertFalse(self.press("w"))
        self.assertFalse(self.press("w"))
        self.release("w")
        self.assertEqual(self.link.count("single"), 1)
        self.assertIsNone(self.control.job)

    def test_external_batch_revokes_idle_authority_and_old_link_callbacks_are_ignored(self):
        self.arm()
        old = self.link
        old._begin()
        self.observe()
        self.assertFalse(self.control.armed)
        self.assertEqual(old.count("stop"), 0)
        self.link = FakeLink(self.settings, lambda: self.now)
        self.control.attach(self.link)
        self.arm()
        self.control.observe(old, old.snapshot())
        self.assertTrue(self.control.armed)
        self.assertTrue(self.press("r"))
        another = FakeLink(self.settings, lambda: self.now)
        self.control.attach(another)
        self.assertEqual(self.link.count("stop"), 1)
        self.assertEqual(another.count("stop"), 0)
        self.assertFalse(self.control.armed)

    def test_external_batch_finishing_between_snapshot_and_enqueue_rejects_keyboard_start(self):
        self.arm()
        run = self.link.run

        def competing_call(*args, **kwargs):
            self.link._begin()
            self.link.finish()
            return run(*args, **kwargs)

        with patch.object(self.link, "run", side_effect=competing_call):
            self.assertFalse(self.press("r"))
        self.assertEqual(self.link.data["job_id"], 1)
        self.assertFalse(self.control.armed)
        self.assertIsNone(self.control.job)
        self.assertEqual(self.link.count("stop"), 0)

    def test_cleared_fault_history_does_not_prevent_manually_confirmed_return(self):
        row = self.link.data["boards"][2]
        row.update(phase=OpenPhase.FAULT, fault="0x20", eligible=False)
        self.link.data.update(state="fault", ready=False, home_marked=True, home_steps=1, home_faulted=True)
        self.assertFalse(self.control.request_confirmation("arm"))
        row.update(fault="", eligible=True)
        self.link.data["ready"] = True
        self.arm()
        self.assertTrue(self.control.request_confirmation("return"))
        self.assertTrue(self.control.confirmation.home[2])
        self.assertTrue(self.control.confirm())
        self.assertEqual(self.link.count("return"), 1)
        self.assertEqual(self.link.count("stop"), 0)

    def test_home_confirmation_requires_fresh_unchanged_state_and_release_does_not_cancel(self):
        self.arm()
        del self.link.data["home_marked"]
        self.assertFalse(self.control.request_confirmation("mark"))
        self.link.data["home_marked"] = False
        self.assertFalse(self.control.request_confirmation("return"))
        self.assertTrue(self.control.request_confirmation("mark"))
        self.assertFalse(self.press("r"))
        self.assertFalse(self.control.confirm())
        self.release("r")
        self.assertTrue(self.control.confirm())
        self.assertEqual(self.link.count("mark"), 1)
        self.link.data["home_steps"] = 2
        self.assertTrue(self.control.request_confirmation("return"))
        self.link.data["home_faulted"] = True
        self.assertFalse(self.control.confirm())
        self.assertEqual(self.link.count("return"), 0)
        self.assertTrue(self.control.request_confirmation("return"))
        self.assertTrue(self.control.confirmation.home[2])
        self.assertTrue(self.control.confirm())
        self.assertFalse(self.press("r"))
        self.release("r")
        self.assertEqual(self.link.count("stop"), 0)
        self.control.set_context(False)
        self.assertEqual(self.link.count("stop"), 1)

    def test_single_move_uses_link_and_invalidates_session_home(self):
        self.arm()
        self.assertTrue(self.control.request_confirmation("mark"))
        self.assertTrue(self.control.confirm())
        self.joint()
        self.assertFalse(self.control.request_confirmation("mark"))
        self.assertFalse(self.control.request_confirmation("return"))
        self.assertTrue(self.control.select_rod(1))
        self.link.reply_selection()
        self.assertTrue(self.press("w"))
        self.assertFalse(self.link.data["home_marked"])


if __name__ == "__main__":
    unittest.main()
