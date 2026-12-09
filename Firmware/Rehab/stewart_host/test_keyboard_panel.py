"""Tk event-path tests with a fake link. No real transports are constructed."""

from pathlib import Path
from tempfile import TemporaryDirectory
import tkinter as tk
from tkinter import ttk
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from app import DesktopApp, ETHERNET_VIEW, SIM_VIEW, USB_VIEW
from keyboard_panel import shortcut
from open_loop_link import now_s
from stewart_motion import Platform
from test_manual_controller import FakeLink, registration


class ShortcutTests(unittest.TestCase):
    def test_modifiers_plus_minus_and_keypad(self):
        cases = (("h", 0, ("home", "return")), ("H", 4, ("home", "mark")),
                 ("h", 8, None), ("w", 4, ("motion", None)), ("W", 1, ("motion", "w")),
                 ("plus", 1, ("speed", 1)), ("equal", 1, ("speed", 1)), ("equal", 0, None),
                 ("KP_Add", 0, ("speed", 1)), ("minus", 0, ("speed", -1)),
                 ("KP_Subtract", 16, ("speed", -1)), ("6", 0, ("rod", 6)))
        for key, modifiers, expected in cases:
            with self.subTest(key=key, modifiers=modifiers):
                self.assertEqual(shortcut(key, modifiers), expected)


class KeyboardPanelTkTests(unittest.TestCase):
    def setUp(self):
        try:
            self.root = tk.Tk()
        except tk.TclError as error:
            self.skipTest(f"Tk display unavailable: {error}")
        self.addCleanup(self.close)
        patcher = patch.object(DesktopApp, "_connect_hardware")
        self.connect = patcher.start()
        self.addCleanup(patcher.stop)
        self.files = TemporaryDirectory()
        self.addCleanup(self.files.cleanup)
        args = SimpleNamespace(boards=Path(self.files.name) / "boards.json",
                               platform=None, camera=None, imu=None, calibration=None, smoke_test=True)
        self.app = DesktopApp(self.root, args)
        self.panel = self.app.keyboard_panel
        self.settings = registration()
        self.settings["open_loop_reference_height_mm"] = Platform(self.app.config).home.position[2] * 1000
        self.app.open_panel.settings = self.settings
        self.app.open_panel.update_preview()
        self.link = FakeLink(self.settings, now_s)
        self.link.thread = None
        self.app.link = self.link
        self.root.update()
        self.show(USB_VIEW)
        self.root.focus_force()
        self.panel.key_surface.focus_force()
        self.root.update()
        self.refresh()

    def close(self):
        if hasattr(self, "app"):
            if not self.app.closing:
                self.app.close()
        else:
            self.root.destroy()

    def show(self, view):
        self.app.active_view = view
        self.app.view.set(view)
        self.app._select_layout()
        self.app.open_tabs.select(self.panel)
        self.root.update()

    def refresh(self):
        self.app.sample = self.link.snapshot()
        self.panel.tick(self.app.link, self.app.sample)
        self.app.redraw()

    def arm(self):
        self.panel.key_surface.focus_force()
        self.root.update()
        self.refresh()
        self.panel.enable_button.invoke()
        self.assertEqual(self.panel.control.confirmation.kind, "arm")
        with patch("keyboard_panel.windows_motion_key_down", return_value=False):
            self.panel.confirm_button.invoke()
        self.assertTrue(self.panel.control.armed)

    def event(self, edge, key, *, state=0, time=1, widget=None):
        target = widget or self.panel.key_surface
        target.event_generate(f"<Key{edge}>", keysym=key, state=state, time=time)

    def tap(self, key, *, state=0):
        self.event("Press", key, state=state)
        self.event("Release", key, state=state, time=2)
        self.root.update()

    def test_usb_and_tcp_share_link_and_x11_paired_repeat_is_ignored(self):
        for view in (USB_VIEW, ETHERNET_VIEW):
            with self.subTest(view=view):
                self.show(view)
                self.arm()
                initial = self.link.count("group")
                self.event("Press", "r", time=100)
                self.event("Press", "r", time=101)
                self.event("Release", "r", time=111)
                self.event("Press", "r", time=111)
                self.root.update()
                self.assertEqual(self.link.count("group"), initial + 1)
                self.assertEqual(self.link.count("stop"), 0)
                self.link.finish()
                self.refresh()
                self.event("Press", "r", time=120)
                self.assertEqual(self.link.count("group"), initial + 1)
                self.event("Release", "r", time=121)
                self.root.update()
                self.app.stop()
                self.link.calls.clear()
                self.assertIs(self.panel.control.link, self.app.link)
        self.connect.assert_not_called()

    def test_explicit_arm_and_confirmed_control_h_vs_h(self):
        self.tap("r")
        self.assertEqual(self.link.count("group"), 0)
        self.panel.enable_button.invoke()
        with patch("keyboard_panel.windows_motion_key_down", return_value=True):
            self.panel.confirm_button.invoke()
        self.assertFalse(self.panel.control.armed)
        self.panel._cancel()
        self.arm()
        self.tap("h", state=4)
        self.assertEqual(self.panel.control.confirmation.kind, "mark")
        self.tap("r")
        self.assertEqual(self.link.count("group"), 0)
        self.assertEqual(self.link.count("mark"), 0)
        self.panel.confirm_button.invoke()
        self.assertEqual(self.link.count("mark"), 1)
        self.link.data.update(home_steps=1, home_faulted=True)
        self.tap("h")
        self.assertEqual(self.panel.control.confirmation.kind, "return")
        self.assertIn("没有滑移", self.panel.prompt_text.get())
        self.panel.confirm_button.invoke()
        self.assertEqual(self.link.count("return"), 1)
        self.tap("space")
        self.assertEqual(self.link.count("stop"), 1)

    def test_entry_and_modal_cancel_authority_and_stop_live_command(self):
        self.arm()
        self.event("Press", "w", time=11)
        entry = ttk.Entry(self.panel)
        entry.pack()
        entry.focus_force()
        self.root.update()
        self.assertFalse(self.panel.control.armed)
        self.assertEqual(self.link.count("stop"), 1)
        self.event("Press", "w", widget=entry)
        self.assertEqual(self.link.count("group"), 1)
        self.link.finish("stopped")
        self.refresh()
        self.arm()
        modal = tk.Toplevel(self.root)
        modal.transient(self.root)
        modal.update_idletasks()
        modal.grab_set()
        modal.focus_force()
        self.root.update()
        self.assertFalse(self.panel.control.armed)
        self.event("Press", "s", widget=modal)
        self.assertEqual(self.link.count("group"), 1)
        modal.destroy()

    def test_releasing_before_repress_even_in_same_event_batch_stops(self):
        self.arm()
        self.event("Press", "r", time=100)
        self.event("Release", "r", time=105)
        self.event("Press", "r", time=106)
        self.root.update()
        self.assertEqual(self.link.count("group"), 1)
        self.assertEqual(self.link.count("stop"), 1)
        self.assertFalse(self.panel.control.armed)

    def test_space_is_consumed_and_esc_and_mouse_stop_disarm(self):
        self.arm()
        button = self.panel.mode_buttons["M"]
        button.focus_force()
        self.root.update()
        self.event("Press", "space", widget=button)
        self.event("Release", "space", widget=button, time=2)
        self.root.update()
        self.assertEqual(self.panel.control.mode, "P")
        self.assertTrue(self.panel.control.armed)
        self.assertEqual(self.link.count("stop"), 1)
        self.event("Press", "Escape", widget=button, time=3)
        self.assertFalse(self.panel.control.armed)
        self.arm()
        self.event("Press", "r", time=10)
        self.assertEqual(self.link.count("group"), 1)
        stops_before_click = self.link.count("stop")
        self.panel.stop_button.invoke()
        self.assertFalse(self.panel.control.armed)
        self.assertEqual(self.link.count("stop"), stops_before_click + 1)

    def test_leaving_tab_blocks_old_entry_points_until_pwm_is_confirmed(self):
        self.arm()
        self.event("Press", "r", time=10)
        self.app.open_tabs.select(self.app.open_panel)
        self.root.update()
        self.assertFalse(self.panel.control.armed)
        self.assertEqual(self.link.count("stop"), 1)
        self.link.finish("stopped")
        self.link.data["boards"][0]["armed"] = True
        self.refresh()
        self.assertTrue(self.app.open_panel.start_button.instate(["disabled"]))
        self.app.open_panel.start()
        self.assertEqual(self.link.count("group"), 1)
        self.link.data["boards"][0]["armed"] = False
        self.refresh()
        self.assertTrue(self.app.open_panel.start_button.instate(["!disabled"]))

    def test_j_and_legacy_single_rod_share_selected_serial(self):
        self.arm()
        self.tap("j")
        self.panel.confirm_button.invoke()
        self.tap("2")
        self.assertEqual(self.app.single_panel.serial, "000000000002")
        self.assertEqual(self.link.wanted, self.app.single_panel.serial)
        self.app.open_tabs.select(self.app.single_panel)
        self.root.update()
        self.refresh()
        self.app.single_panel.selection.set("000000000003 · 杆 3")
        self.app.single_panel.select()
        self.refresh()
        self.assertEqual(self.panel.control.selected_slot, 3)
        self.assertEqual(self.link.wanted, "000000000003")
        self.assertEqual(self.link.count("single"), 0)

    def test_view_switch_waits_for_stop_and_simulation_has_no_keyboard_controls(self):
        self.arm()
        self.event("Press", "r", time=10)
        self.app.view.set(ETHERNET_VIEW)
        self.app.switch_view()
        self.assertEqual(self.app.view.get(), USB_VIEW)
        self.assertIs(self.app.link, self.link)
        self.assertEqual(self.link.count("stop"), 1)
        self.link.finish("stopped")
        self.refresh()
        self.app.view.set(SIM_VIEW)
        self.app.switch_view()
        self.assertEqual(self.app.view.get(), SIM_VIEW)
        self.assertIsNone(self.app.link)
        self.assertFalse(self.panel.control.armed)
        self.assertEqual(self.link.count("close"), 1)
        self.connect.assert_not_called()

    def test_fault_history_revokes_and_configuration_waits_for_stop(self):
        self.arm()
        with patch("app.show_fault_history") as history:
            self.app.open_fault_history()
            history.assert_called_once()
        self.assertFalse(self.panel.control.armed)
        self.arm()
        self.event("Press", "r", time=10)
        with patch("app.ProvisionDialog") as dialog:
            self.app.open_provisioning()
            dialog.assert_not_called()
        self.assertFalse(self.panel.control.armed)
        self.assertEqual(self.link.count("stop"), 1)

    def test_minimize_and_window_close_stop_active_commands(self):
        self.arm()
        self.event("Press", "r", time=10)
        self.root.iconify()
        self.root.update()
        self.assertFalse(self.panel.control.armed)
        self.assertEqual(self.link.count("stop"), 1)
        self.link.finish("stopped")
        self.root.deiconify()
        self.root.update()
        self.arm()
        self.event("Press", "w", time=20)
        self.app.close()
        self.assertTrue(self.app.closing)
        self.assertEqual(self.link.count("stop"), 2)
        self.assertEqual(self.link.count("close"), 1)


if __name__ == "__main__":
    unittest.main()
