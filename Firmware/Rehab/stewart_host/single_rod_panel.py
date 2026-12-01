"""Single-actuator setup, finite jogs and test records for the platform app."""

import csv
from copy import deepcopy
from datetime import datetime
import math
import struct
import tkinter as tk
from tkinter import filedialog, ttk

from native_faults import clear_board
from open_loop_link import MAX_MOVE_MS
from open_loop_panel import ACTIVE, STATES, save_settings, text_number


FIELDS = (
    ("行程 rad", "25"), ("速度 rad/s", "20"), ("加速度 rad/s²", "10"),
    ("电流 A", "1"), ("建流 s", "1"),
)
OBSERVED = ("未确认", "伸出", "回缩")


def make_single_profile(direction, distance, speed, acceleration, current, ramp):
    try:
        values = (float(value) for value in (distance, speed, acceleration, current, ramp))
        distance, speed, acceleration, current, ramp = struct.unpack("<5f", struct.pack("<5f", *values))
    except (ValueError, TypeError, OverflowError, struct.error):
        raise ValueError("请输入可由板卡接收的有限正数") from None
    if direction not in (-1, 1) or not all(
            math.isfinite(value) and value > 0 for value in (distance, speed, acceleration, current, ramp)):
        raise ValueError("方向或单杆参数无效，参数须为有限正数")
    if distance > 6000 or speed > 450:
        raise ValueError("项目上限为 6000 rad、450 rad/s")
    try:
        current_ramp, = struct.unpack("<f", struct.pack("<f", current / ramp))
    except OverflowError:
        current_ramp = math.inf
    if not math.isfinite(current_ramp) or current_ramp <= 0:
        raise ValueError("电流和建流时间的组合超出板卡数值范围")
    ramp_distance = speed**2 / (2 * acceleration)
    motion = (math.sqrt(2 * distance / acceleration) if distance <= ramp_distance
              else speed / acceleration + (distance - ramp_distance) / speed)
    seconds = max(motion, ramp) + 0.3
    if seconds * 1000 > MAX_MOVE_MS:
        raise ValueError("预计运行时间超过板端 1350 s 时限")
    duration = min(MAX_MOVE_MS, math.ceil((seconds + 0.7) * 1000))
    return (direction * distance, direction * speed, acceleration, current, ramp), duration


def apply_verified_settings(settings, serial, travelled, observed, current, ramp):
    if observed not in OBSERVED[1:] or not math.isfinite(travelled) or travelled == 0:
        raise ValueError("请先完成试动并记录实际伸缩方向")
    updated = deepcopy(settings)
    for row in updated.get("boards", ()):
        if row["serial"].upper() == serial:
            positive_extends = (travelled > 0) == (observed == "伸出")
            row.update(extend_sign=1 if positive_extends else -1, current_a=current, ramp_s=ramp)
            return updated
    raise ValueError("请先按物理杆号登记该板卡")


class SingleRodPanel(ttk.Frame):
    def __init__(self, parent, app):
        super().__init__(parent, style="Workspace.TFrame", padding=(20, 18))
        self.app = app
        self.serial = ""
        self.choices = {}
        self.record = None
        self.selection = tk.StringVar()
        self.direction = tk.StringVar(value="正向")
        self.values = [tk.StringVar(value=initial) for _, initial in FIELDS]
        self.connection = tk.StringVar(value="等待板卡连接")
        self.results = tk.StringVar()
        self.reference = tk.StringVar()
        self.observed = tk.StringVar(value=OBSERVED[0])
        panel = ttk.Frame(self, style="Panel.TFrame", padding=16)
        panel.pack(fill="x")
        ttk.Label(panel, text="板卡", style="Text.TLabel").grid(row=0, column=0, sticky="w")
        self.picker = ttk.Combobox(panel, width=33, textvariable=self.selection, state="readonly")
        self.picker.grid(row=0, column=1, columnspan=3, sticky="w")
        self.picker.bind("<<ComboboxSelected>>", self.select)
        self.settings_button = ttk.Button(panel, text="板卡登记与参数", command=lambda: app.open_panel.edit_settings())
        self.settings_button.grid(row=0, column=4, columnspan=2, sticky="e")
        ttk.Label(panel, textvariable=self.connection, style="Caption.TLabel", wraplength=820).grid(
            row=1, column=0, columnspan=6, sticky="w", pady=(8, 4))
        ttk.Label(panel, textvariable=self.reference, style="Caption.TLabel", wraplength=820).grid(
            row=2, column=0, columnspan=6, sticky="w")
        ttk.Label(panel, text="电角方向", style="Text.TLabel").grid(row=3, column=0, sticky="w", pady=(14, 4))
        self.direction_picker = ttk.Combobox(panel, textvariable=self.direction, values=("正向", "反向"),
                                             state="readonly", width=11)
        self.direction_picker.grid(row=4, column=0, sticky="w", padx=(0, 12))
        self.entries = []
        for col, ((label, _), variable) in enumerate(zip(FIELDS, self.values), 1):
            ttk.Label(panel, text=label, style="Text.TLabel").grid(row=3, column=col, sticky="w", pady=(14, 4))
            entry = ttk.Entry(panel, textvariable=variable, width=12)
            entry.grid(row=4, column=col, sticky="w", padx=(0, 12))
            self.entries.append(entry)
        self.start_button = ttk.Button(panel, text="启动单杆", style="Start.TButton", command=self.start)
        self.start_button.grid(row=5, column=0, pady=(12, 0), sticky="w")
        self.stop_button = ttk.Button(panel, text="停止单杆", style="Stop.TButton", command=app.stop)
        self.stop_button.grid(row=5, column=1, pady=(12, 0), sticky="w")
        self.clear_button = ttk.Button(panel, text="清故障", command=self.clear_faults)
        self.clear_button.grid(row=5, column=2, pady=(12, 0), sticky="w")
        self.rl_button = ttk.Button(panel, text="R/L 参数",
                                    command=lambda: app.open_provisioning(serial=self.serial))
        self.rl_button.grid(row=5, column=3, columnspan=2, pady=(12, 0), sticky="w")
        ttk.Label(panel, textvariable=self.results, style="Text.TLabel", wraplength=820).grid(
            row=6, column=0, columnspan=6, sticky="w", pady=(12, 0))

        trail = ttk.Frame(self, style="Panel.TFrame", padding=12)
        trail.pack(fill="x", pady=(14, 0))
        ttk.Label(trail, text="实际杆运动", style="Text.TLabel").grid(row=0, column=0, padx=(0, 8))
        self.observer = ttk.Combobox(trail, textvariable=self.observed, values=OBSERVED, state="readonly", width=10)
        self.observer.grid(row=0, column=1, padx=(0, 8))
        self.save_button = ttk.Button(trail, text="将本次参数记入该杆", command=self.save)
        self.save_button.grid(row=0, column=2, padx=(0, 8))
        self.export_button = ttk.Button(trail, text="导出本次 CSV", command=self.export)
        self.export_button.grid(row=0, column=3)
        ttk.Label(self, textvariable=app.notice, style="Footer.TLabel", wraplength=900).pack(anchor="w", pady=(10, 0))
        self.paint({})

    @property
    def settings(self):
        return self.app.open_panel.settings

    def select(self, _event=None):
        serial = self.choices.get(self.selection.get(), "")
        if not serial or self.app.link is None or not self.app.link.select_single(serial):
            self.app.notice.set("当前无法切换板卡，请先确认运行已停止")
            return
        if serial == self.serial:
            return
        self.serial = serial
        self.app.notice.set("")
        self.observed.set(OBSERVED[0])
        for variable, (_, default) in zip(self.values, FIELDS):
            variable.set(default)
        row = next((row for row in self.settings.get("boards", ()) if row["serial"].upper() == serial), {})
        for variable, key in zip(self.values[-2:], ("current_a", "ramp_s")):
            if key in row:
                variable.set(str(row[key]))

    def start(self):
        link = self.app.link
        if link is None or self.app.closing or not self.serial:
            return
        try:
            direction = 1 if self.direction.get() == "正向" else -1
            row, duration = make_single_profile(direction, *(var.get() for var in self.values))
            job = link.run_single(self.serial, row, duration)
            if job is None:
                raise ValueError("单杆状态刚刚改变，请核对连接和待机状态")
        except (ValueError, RuntimeError) as error:
            self.app.notice.set(str(error))
            return
        self.observed.set(OBSERVED[0])
        self.record = dict(job=job, serial=self.serial, planned=row, status=None,
                           started=datetime.now().isoformat(timespec="seconds"))
        self.app.notice.set("")

    def clear_faults(self):
        link = self.app.link
        if link is None or self.app.closing or not self.serial:
            return
        action = None
        if self.app.open_transport == "USB":
            firmware_repo = self.settings.get("firmware_repo")
            action = lambda serial: clear_board(serial, firmware_repo)
        if link.clear_single(self.serial, action):
            self.app.notice.set("")
        else:
            self.app.notice.set("请先确认所选板卡已连接、待机且 PWM 关闭")

    def paint(self, sample):
        registered = {row["serial"].upper(): row["slot"] for row in self.settings.get("boards", ()) if row["serial"]}
        serials = list(dict.fromkeys((*registered, *sample.get("unregistered", ()), self.serial)))
        self.choices = {f"{serial} · 杆 {registered[serial]}" if serial in registered else f"{serial} · 待登记": serial
                        for serial in serials if serial}
        self.picker.configure(values=tuple(self.choices))
        label = next((label for label, serial in self.choices.items() if serial == self.serial), "")
        self.selection.set(label)
        row = sample.get("single") or {}
        if row.get("serial") != self.serial:
            row = {}
        detail = row.get("transport_detail") or ("未连接" if self.serial else "选择要调试的板卡")
        transport = self.app.open_transport
        if not row.get("connected") and row.get("port"):
            detail += " · " + row["port"]
        self.connection.set(f"Connected to device {self.serial} via {transport} · {detail}"
                            if row.get("connected") else detail)
        references = self.settings.get("rl_reference_by_serial")
        reference = references.get(self.serial) if isinstance(references, dict) else None
        keys = ("resistance_ohm", "inductance_mh", "source_serial", "status")
        if isinstance(reference, dict) and all(key in reference for key in keys):
            self.reference.set(f"R/L 参考 · {reference['resistance_ohm']} Ω / {reference['inductance_mh']} mH"
                               f" · 来源 {reference['source_serial']} · {reference['status']}")
        else:
            self.reference.set("")
        state = sample.get("state", "offline")
        is_run = bool(self.serial and sample.get("run_serial") == self.serial)
        reason = sample.get("reason", "") if is_run or not self.app.link else ""
        pwm = {None: "—", False: "关闭", True: "使能"}.get(row.get("armed"), "—")
        axis = row.get("axis_state")
        status = "就绪" if sample.get("single_ready") else ("等待板端就绪" if row.get("connected") else "")
        if is_run and (state in ACTIVE or not sample.get("stop_confirmed", True)):
            status = STATES.get(state, state) if state in ACTIVE else "停止未确认"
        clear_notice = sample.get("clear_notice", "") if row else ""
        diagnostics = " · ".join(part for part in (clear_notice, reason, row.get("fault")) if part)
        self.results.set(f"{status}  目标 {text_number(row.get('target_rad'))} rad  ·  "
                         f"累计 {text_number(row.get('travelled_rad'))} rad  ·  轴状态 {axis if axis is not None else '—'}"
                         f"  ·  PWM {pwm}  ·  {diagnostics or '—'}")
        result = sample.get("single_result")
        if (result and self.record and sample.get("job_id") == self.record["job"]
                and result["serial"] == self.record["serial"]):
            if self.record["status"] is None:
                self.record["status"] = dict(result, confirmed=sample.get("stop_confirmed"))
            if self.record["status"]["confirmed"] is False and sample.get("stop_confirmed"):
                self.record["status"].update(confirmed=True, reason=sample["reason"])
        busy = sample.get("busy", False) or self.app.closing
        outcome = self.current_outcome()
        self.start_button.state(["!disabled"] if sample.get("single_ready") and not busy and row else ["disabled"])
        self.stop_button.state(["!disabled"] if is_run and busy and not sample.get("clearing")
                               and not self.app.closing else ["disabled"])
        self.clear_button.state(["!disabled"] if sample.get("single_clear_ready") and not busy and row
                                 else ["disabled"])
        self.rl_button.state(["disabled"] if busy or self.app.provisioning is not None else ["!disabled"])
        for widget in (self.picker, self.direction_picker, self.settings_button, *self.entries):
            widget.state(["disabled"] if busy else ["!disabled"])
        self.observer.state(["!disabled"] if outcome and not busy else ["disabled"])
        self.save_button.state(["!disabled"] if outcome and outcome["result"] == "complete"
                               and outcome["confirmed"] and self.serial in registered and not busy else ["disabled"])
        self.export_button.state(["!disabled"] if outcome else ["disabled"])

    def current_outcome(self):
        return self.record["status"] if self.record and self.record["serial"] == self.serial else None

    def save(self):
        outcome = self.current_outcome()
        if not outcome or outcome["result"] != "complete" or not outcome["confirmed"]:
            return
        if self.app.link is None or self.app.link.snapshot().get("busy"):
            return
        try:
            updated = apply_verified_settings(self.settings, self.serial, outcome.get("travelled_rad") or 0,
                                              self.observed.get(), *self.record["planned"][-2:])
            save_settings(self.app.args.boards, updated)
        except (OSError, ValueError, TypeError) as error:
            self.app.notice.set(str(error))
            return
        self.app.open_panel.load()
        self.app.notice.set("已保存该杆的伸出符号、电流和建流时间")

    def export(self):
        outcome = self.current_outcome()
        if not outcome:
            return
        path = filedialog.asksaveasfilename(parent=self, defaultextension=".csv", initialfile="单杆试验.csv",
                                            filetypes=[("CSV", "*.csv")])
        if not path:
            return
        try:
            with open(path, "w", encoding="utf-8-sig", newline="") as stream:
                writer = csv.writer(stream)
                writer.writerow(("时间", "板卡序列号", "杆号", "目标 rad", "速度 rad/s", "加速度 rad/s²", "电流 A",
                                 "建流 s", "累计 rad", "进入开环 tick ms", "轴状态", "PWM", "故障", "结果",
                                 "停机已确认", "说明", "实际杆运动"))
                writer.writerow((self.record["started"], self.serial, outcome.get("slot") or "",
                                 *self.record["planned"], outcome.get("travelled_rad"), outcome.get("started_tick"),
                                 outcome.get("axis_state"), outcome.get("armed"), outcome.get("fault"),
                                 STATES[outcome["result"]], outcome["confirmed"], outcome["reason"], self.observed.get()))
        except OSError as error:
            self.app.notice.set(str(error))
            return
        self.app.notice.set(f"已导出 · {path}")
