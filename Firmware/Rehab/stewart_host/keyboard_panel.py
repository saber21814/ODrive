"""Scoped Tk keyboard input and status for the manual open-loop controller."""

import sys
import tkinter as tk
from tkinter import ttk

from manual_controller import KEYMAP, MODES, MOTION_KEYS, SPEEDS, STEPS, ManualController
from open_loop_panel import STATES, text_number


CONFIRM_TEXT = {
    "arm": "请确认平台空载、台架支撑可靠、剩余行程和限位已核对，并且独立硬件急停可用。确认前请松开运动键。",
    "joint": "单杆可能带动其余机构。请确认台架已有机械支撑、单杆移动不会造成干涉，且硬件急停可用。",
    "mark": "请现场核对平台已停止，并处于要记住的实际位置。设定后会清除此前的会话动作记录。",
    "return": "将按指令电角记录有限归位。请确认原路径有足够行程和间隙，归位后现场测量位置。",
}
SHIFT_MASK, CONTROL_MASK = 0x0001, 0x0004
ALT_META_MASK = 0x0008 | 0x0040 | 0x0080 | 0x20000


def shortcut(keysym, state):
    key = keysym.lower()
    if key in ("space", "escape"):
        return key, None
    if key in MOTION_KEYS:
        return "motion", None if state & (CONTROL_MASK | ALT_META_MASK) else key
    if state & ALT_META_MASK:
        return None
    if key == "h":
        return "home", "mark" if state & CONTROL_MASK else "return"
    if state & CONTROL_MASK:
        return None
    if key.upper() in MODES:
        return "mode", key.upper()
    if key in ("plus", "kp_add") or (key == "equal" and state & SHIFT_MASK):
        return "speed", 1
    if key in ("minus", "kp_subtract"):
        return "speed", -1
    key = key.removeprefix("kp_")
    if len(key) == 1 and key in "123456":
        return "rod", int(key)
    return None


def windows_motion_key_down():
    # Tk cannot see keys pressed outside this window. Sample their physical
    # state when arming on Windows so a held key cannot enter as auto-repeat.
    if sys.platform != "win32":
        return False
    import ctypes

    key_state = ctypes.windll.user32.GetAsyncKeyState
    key_state.restype = ctypes.c_short
    return any(key_state(ord(key.upper())) & 0x8000 for key in MOTION_KEYS)


class KeyboardPanel(ttk.Frame):
    def __init__(self, parent, app):
        super().__init__(parent, style="Workspace.TFrame", padding=(16, 10))
        self.app = app
        self.control = ManualController(app.config, lambda: app.open_panel.settings, app.notice.set)
        self.down = {}
        self.releases = {}
        self.focus_check = None
        self.input_widgets = set()
        self.status, self.settings_text, self.home_text, self.prompt_text = (tk.StringVar() for _ in range(4))
        self._layout()
        root = app.root
        root.bind("<FocusIn>", self._focus_in, add="+")
        root.bind("<FocusOut>", self._focus_out, add="+")
        root.bind("<Unmap>", self._unmap, add="+")
        parent.bind("<<NotebookTabChanged>>", self._tab_changed, add="+")

    def _button(self, parent, text, command, *, style="TButton"):
        button = ttk.Button(parent, text=text, command=command, style=style, takefocus=False)
        self._bind_input(button)
        return button

    def _bind_input(self, widget):
        self.input_widgets.add(widget)
        widget.bind("<KeyPress>", self.key_press)
        widget.bind("<KeyRelease>", self.key_release)

    def _layout(self):
        style = ttk.Style(self)
        style.configure("JogKey.TLabel", background="#e1ebf0", foreground="#163142", padding=(8, 8))
        style.configure("JogHeld.TLabel", background="#096d68", foreground="#ffffff", padding=(8, 8))
        style.configure("JogOff.TLabel", background="#f0f3f5", foreground="#526978", padding=(8, 8))
        style.configure("JogStop.TLabel", background="#f6dde0", foreground="#8b2332", padding=(8, 8))
        panel = ttk.Frame(self, style="Panel.TFrame", padding=(12, 8))
        panel.pack(fill="x")
        panel.columnconfigure(0, weight=1)
        ttk.Label(panel, textvariable=self.status, style="Heading.TLabel").grid(row=0, column=0, sticky="w")
        self.enable_button = self._button(panel, "启用键盘", lambda: self._ask("arm"), style="Start.TButton")
        self.enable_button.grid(row=0, column=1, padx=8)
        self.stop_button = self._button(panel, "停止 / 解除授权", self.app.stop, style="Stop.TButton")
        self.stop_button.grid(row=0, column=2)
        ttk.Label(panel, text="开环空载试验 · 电角为指令积分 · 每次动作前核对剩余行程",
                  style="Caption.TLabel").grid(row=1, column=0, columnspan=3, sticky="w", pady=(4, 2))
        self.key_surface = ttk.Frame(panel, style="Panel.TFrame", takefocus=True)
        self.key_surface.grid(row=2, column=0, columnspan=3, sticky="ew", pady=(6, 0))
        self._bind_input(self.key_surface)
        self.keys = {}
        for col in range(3):
            self.key_surface.columnconfigure(col, weight=1, uniform="keys")
        for index, key in enumerate(("q", "w", "e", "a", "s", "d", "r", "space", "f")):
            label = ttk.Label(self.key_surface, anchor="center")
            label.grid(row=index // 3, column=index % 3, padx=2, pady=2, sticky="ew")
            self.keys[key] = label
        controls = ttk.Frame(panel, style="Panel.TFrame")
        controls.grid(row=3, column=0, columnspan=3, sticky="ew", pady=(8, 2))
        self.mode_buttons = {}
        for mode, label in MODES.items():
            button = self._button(controls, f"{mode}  {label}", lambda mode=mode: self._mode(mode))
            button.pack(side="left", padx=(0, 5))
            self.mode_buttons[mode] = button
        self.speed_buttons = []
        for step, label in ((-1, "−"), (1, "+")):
            button = self._button(controls, label, lambda step=step: self._speed(step))
            button.pack(side="left", padx=(0, 5))
            self.speed_buttons.append(button)
        ttk.Label(controls, text="rad", style="Caption.TLabel").pack(side="left", padx=(3, 4))
        self.amplitude_buttons = {}
        for amplitude in STEPS:
            button = self._button(controls, str(amplitude), lambda amplitude=amplitude: self._amplitude(amplitude))
            button.pack(side="left", padx=(0, 5))
            self.amplitude_buttons[amplitude] = button
        ttk.Label(panel, textvariable=self.settings_text, style="Caption.TLabel").grid(
            row=4, column=0, columnspan=3, sticky="w", pady=3)

        actions = ttk.Frame(panel, style="Panel.TFrame")
        actions.grid(row=5, column=0, columnspan=3, sticky="ew", pady=(2, 0))
        self.mark_button = self._button(actions, "Ctrl+H  设为起点", lambda: self._ask("mark"))
        self.mark_button.pack(side="left", padx=(0, 5))
        self.home_button = self._button(actions, "H  返回起点", lambda: self._ask("return"))
        self.home_button.pack(side="left", padx=(0, 10))
        ttk.Label(actions, text="J 选杆", style="Caption.TLabel").pack(side="left", padx=(0, 4))
        self.rod_buttons = {}
        for slot in range(1, 7):
            button = self._button(actions, str(slot), lambda slot=slot: self._select_rod(slot))
            button.configure(width=2)
            button.pack(side="left", padx=(0, 3))
            self.rod_buttons[slot] = button
        ttk.Label(panel, textvariable=self.home_text, style="Caption.TLabel").grid(
            row=6, column=0, columnspan=3, sticky="w", pady=(4, 0))
        self.prompt = ttk.Frame(panel, style="Panel.TFrame")
        self.prompt.grid(row=7, column=0, columnspan=3, sticky="ew", pady=(5, 0))
        self.prompt.columnconfigure(0, weight=1)
        ttk.Label(self.prompt, textvariable=self.prompt_text, style="Text.TLabel", wraplength=670).grid(
            row=0, column=0, sticky="w")
        self.confirm_button = self._button(self.prompt, "确认执行", self._confirm, style="Start.TButton")
        self.confirm_button.grid(row=0, column=1, padx=5)
        self._button(self.prompt, "取消", self._cancel).grid(row=0, column=2)
        self.prompt.grid_remove()

        columns = ("slot", "serial", "connected", "target_rad", "travelled_rad", "axis_state", "armed", "fault")
        self.table = ttk.Treeview(self, columns=columns, show="headings", height=6, takefocus=False)
        for key, title, width in zip(columns, ("杆号", "板卡序列号", "连接", "目标 rad", "电角累计（指令积分）",
                                                "轴状态", "PWM", "故障 / 诊断"),
                                     (52, 122, 74, 89, 165, 65, 64, 220)):
            self.table.heading(key, text=title, anchor="w")
            self.table.column(key, width=width, minwidth=48, anchor="w", stretch=key == "fault")
        for slot in range(1, 7):
            self.table.insert("", "end", iid=str(slot))
        self.table.pack(fill="x", pady=(8, 0))
        ttk.Label(self, textvariable=self.app.notice, style="Footer.TLabel", wraplength=850).pack(
            anchor="w", pady=(4, 0))

    def _visible(self):
        app = self.app
        return (not app.closing and app.provisioning is None and app.open_tabs.winfo_ismapped()
                and app.active_view == app.view.get() and app.open_tabs.select() == str(self)
                and app.open_tabs.winfo_viewable())

    def _eligible(self):
        root = self.app.root
        return (self._visible() and root.state() not in ("iconic", "withdrawn")
                and root.grab_current() is None and root.focus_displayof() in self.input_widgets)

    def _focus_in(self, event):
        if (self.control.context and event.widget not in self.input_widgets
                and self.app.root.focus_displayof() not in self.input_widgets):
            self.suspend()

    def _focus_out(self, event):
        if event.widget is self.app.root or event.widget in self.input_widgets:
            if self.focus_check is None:
                self.focus_check = self.after_idle(self._check_focus)

    def _check_focus(self):
        self.focus_check = None
        if not self._eligible():
            self.suspend()

    def _unmap(self, event):
        if event.widget is self.app.root or event.widget is self:
            self.suspend()

    def _tab_changed(self, _event):
        if not self._visible():
            self.suspend()

    def suspend(self):
        self.control.set_context(False)
        if self.focus_check is not None:
            self.after_cancel(self.focus_check)
            self.focus_check = None
        for _, timer in self.releases.values():
            self.after_cancel(timer)
        self.releases.clear()
        self.down.clear()

    def tick(self, link, sample):
        self.control.attach(link, self.app.single_panel.serial)
        if self._eligible():
            self.control.set_context(True)
        elif self.control.context:
            self.suspend()
        self.control.observe(link, sample)

    def _take_focus(self):
        if not self._visible():
            return False
        if self.app.root.focus_displayof() not in self.input_widgets:
            self.key_surface.focus_set()
        active = self._eligible()
        self.control.set_context(active)
        return active

    def _mode(self, mode):
        if self._take_focus():
            self.control.set_mode(mode)
        self.paint()

    def _speed(self, step):
        if self._take_focus():
            self.control.change_speed(step)
        self.paint()

    def _amplitude(self, amplitude):
        if self._take_focus():
            self.control.set_amplitude(amplitude)
        self.paint()

    def _select_rod(self, slot):
        if self._take_focus() and self.control.select_rod(slot):
            self.app.single_panel.set_selected_serial(self.control.serial)
        self.paint()

    def _ask(self, kind):
        if self._take_focus():
            self.control.request_confirmation(kind)
        self.paint()

    def _confirm(self):
        if not self._take_focus():
            return
        ticket = self.control.confirmation
        if ticket and ticket.kind == "arm" and windows_motion_key_down():
            self.app.notice.set("请先松开所有运动键")
            return
        # Keep actual keyboard focus on the input surface when the prompt is hidden.
        self.key_surface.focus_set()
        self.control.confirm()
        self.paint()

    def _cancel(self):
        if self._take_focus():
            self.key_surface.focus_set()
        self.control.cancel_confirmation()
        self.paint()

    @staticmethod
    def _source(event):
        return event.keycode or event.keysym.lower()

    def key_press(self, event):
        command = shortcut(event.keysym, event.state)
        if not command or not self._eligible():
            return None
        self.control.set_context(True)
        source = self._source(event)
        pending = self.releases.pop(source, None)
        if pending:
            when, timer = pending
            self.after_cancel(timer)
            if when == event.time:
                return "break"  # X11 auto-repeat may emit a paired release and press.
            self._released(source)
        if source in self.down:
            return "break"
        kind, value = self.down[source] = command
        if kind == "motion":
            self.control.press_action(KEYMAP[self.control.mode].get(value), source=source)
        elif kind in ("space", "escape") and (self.control.armed or self.control.confirmation):
            self.control.stop(disarm=kind == "escape", all_tasks=self.control.armed)
        elif self.control.armed and self.control.confirmation is None:
            if kind == "mode":
                self.control.set_mode(value)
            elif kind == "speed":
                self.control.change_speed(value)
            elif kind == "rod":
                if self.control.select_rod(value):
                    self.app.single_panel.set_selected_serial(self.control.serial)
            elif kind == "home":
                self.control.request_confirmation(value)
        self.paint()
        return "break"

    def key_release(self, event):
        source = self._source(event)
        if source not in self.down:
            return "break" if self._eligible() and shortcut(event.keysym, event.state) else None
        if source not in self.releases:
            timer = self.after_idle(self._flush_release, source)
            self.releases[source] = event.time, timer
        return "break"

    def _flush_release(self, source):
        self.releases.pop(source, None)
        if not self._eligible():
            self.suspend()
        else:
            self._released(source)
            self.paint()

    def _released(self, source):
        kind, _ = self.down.pop(source, (None, None))
        if kind == "motion":
            self.control.release_action(source=source)

    @staticmethod
    def _enabled(button, enabled, selected=False):
        button.state(("!disabled" if enabled else "disabled", "selected" if selected else "!selected"))

    def paint(self):
        control = self.control
        sample = control.sample
        rows = {row["slot"]: row for row in sample.get("boards", ()) if isinstance(row, dict) and "slot" in row}
        connected = sum(row.get("connected") is True for row in rows.values())
        phase = STATES.get(sample.get("state"), "—")
        if sample.get("state") == "fault" and (sample.get("ready") or sample.get("single_ready")):
            phase = "上次任务故障"
        authorization = "已授权" if control.armed else "未授权"
        self.status.set(f"{self.app.open_transport}  {connected}/6 路  ·  {MODES[control.mode]}  ·  "
                        f"{authorization}  ·  {control.state.value} / {phase}")
        held = {value for kind, value in self.down.values() if kind == "motion"}
        space_held = any(kind == "space" for kind, _ in self.down.values())
        for key, label in self.keys.items():
            action = KEYMAP[control.mode].get(key)
            if key == "space":
                label.configure(text="Space   全组停止", style="JogHeld.TLabel" if space_held else "JogStop.TLabel")
            else:
                label.configure(text=f"{key.upper()}   {action.label if action else '禁用'}",
                                style="JogHeld.TLabel" if key in held else
                                "JogKey.TLabel" if action else "JogOff.TLabel")
        line = (f"速度档 {control.speed} rad/s（上限档 {SPEEDS[-1]}）  ·  振幅 {control.amplitude} rad  ·  "
                f"选中杆 {control.selected_slot or '—'}  ·  Esc 停止并解除授权")
        if control.timing:
            action, seconds, peak = control.timing
            line += f"  ·  {action}预计 {seconds:.2f} s / 峰值 {peak:.2f} rad/s"
        self.settings_text.set(line)
        detail = control.problem or sample.get("home_notice") or "会话起点依赖指令记录，现场核对实际位置"
        self.home_text.set(detail)
        configuring = control.settings_available
        can_home = configuring and control.armed and control.mode != "J" and sample.get("ready") is True
        self._enabled(self.enable_button, configuring and not control.armed and not control.problem)
        self._enabled(self.mark_button, can_home)
        self._enabled(self.home_button, can_home and sample.get("home_marked") and sample.get("home_steps"))
        self._enabled(self.stop_button, control.link is not None)
        for mode, button in self.mode_buttons.items():
            self._enabled(button, configuring, mode == control.mode)
        for button in self.speed_buttons:
            self._enabled(button, configuring)
        for amplitude, button in self.amplitude_buttons.items():
            self._enabled(button, configuring, amplitude == control.amplitude)
        for slot, button in self.rod_buttons.items():
            self._enabled(button, configuring and control.mode == "J", slot == control.selected_slot)
        if control.confirmation:
            ticket = control.confirmation
            text = CONFIRM_TEXT[ticket.kind]
            if ticket.kind == "return" and ticket.home[2]:
                text += " 故障后归位还须现场确认故障停机后平台没有滑移。"
            self.prompt_text.set(text)
            self._enabled(self.confirm_button, not control.holding)
            self.prompt.grid()
        else:
            self.prompt.grid_remove()

        for slot in range(1, 7):
            row = rows.get(slot, {})
            armed = row.get("armed")
            self.table.item(str(slot), values=(
                slot, row.get("serial") or "—", "已连接" if row.get("connected") else "未连接",
                text_number(row.get("target_rad")), text_number(row.get("travelled_rad")),
                row.get("axis_state") if row.get("axis_state") is not None else "—",
                "—" if armed is None else "使能" if armed else "关闭", row.get("fault") or "—"))
