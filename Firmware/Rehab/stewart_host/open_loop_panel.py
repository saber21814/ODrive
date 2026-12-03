"""Controls and local settings for the six-actuator electrical-angle test."""

from copy import deepcopy
import csv
from datetime import datetime
import json
import math
from pathlib import Path
import struct
import tempfile
import tkinter as tk
from tkinter import filedialog, messagebox, ttk

from open_loop_link import MAX_MOVE_MS, MAX_MOVE_RAD, MAX_MOVE_SPEED
from platform_link import read_boards
from rh_transport import board_address


PRESETS = {"Z 升降": 2, "横滚": 3, "俯仰": 4, "X 平移": 0, "Y 平移": 1, "偏航": 5}
STEPS = (25, 50, 80)
DEFAULT_SPEED = 20.0
GROUP_ACCELERATION = 10.0
WIRE_ROD = struct.Struct("<5f")
WIRE_FLOAT = struct.Struct("<f")
ACTIVE = {"preparing", "scheduled", "running", "stopping"}
STATES = {"idle": "待机", "preparing": "准备中", "scheduled": "等待同步启动", "running": "运行中",
          "stopping": "正在停止", "complete": "电角目标完成", "stopped": "已停止",
          "fault": "故障", "offline": "未连接"}


def group_timing(targets):
    seconds, peak = 0.0, 0.0
    for distance, speed, acceleration, _, ramp in targets:
        if not distance:
            continue
        distance, speed = abs(distance), abs(speed)
        ramp_distance = speed**2 / (2 * acceleration)
        if distance <= ramp_distance:
            motion = math.sqrt(2 * distance / acceleration)
            rod_peak = acceleration * motion
        else:
            motion = speed / acceleration + (distance - ramp_distance) / speed
            rod_peak = speed
        seconds, peak = max(seconds, motion, ramp), max(peak, rod_peak)
    return seconds, peak


def make_profile(config, settings, preset, direction, amplitude, speed=DEFAULT_SPEED):
    if preset not in PRESETS or direction not in (-1, 1):
        raise ValueError("请选择有效的平台方向与正反向")
    amplitude = parse_setting(amplitude, "最大单杆电角", MAX_MOVE_RAD, "rad")
    speed = parse_setting(speed, "最大单杆速度", MAX_MOVE_SPEED, "rad/s")
    rows = settings["boards"]
    if any(not row["serial"] for row in rows):
        raise ValueError("请补齐六路板卡序列号")
    if any(row.get("extend_sign") not in (-1, 1) for row in rows):
        raise ValueError("请按单杆试验记录填写六路伸出符号")
    try:
        electrical = [(float(row["current_a"]), float(row["ramp_s"])) for row in rows]
    except (KeyError, ValueError, TypeError):
        raise ValueError("请填写六路单杆已验证的电流和建流时间") from None
    if not all(math.isfinite(value) and value > 0 for pair in electrical for value in pair):
        raise ValueError("电流和建流时间须为有限正数")
    reference = settings.get("open_loop_reference_height_mm")
    if reference is None:
        reference = config["calibration"].get("home_height_mm")
    if reference is None:
        if preset != "Z 升降":
            raise ValueError("请先录入装配参考高度，当前可测试对称升降")
        weights = [1.0] * 6
    else:
        from stewart_motion import Platform

        geometry = deepcopy(config)
        geometry["calibration"]["home_height_mm"] = float(reference)
        platform = Platform(geometry)
        if platform.condition(platform.home) >= geometry["limits"]["condition_reject"]:
            raise ValueError("装配参考位姿接近奇异点")
        column = platform.jacobian(platform.home)[:, PRESETS[preset]]
        peak = max(abs(column))
        if not math.isfinite(peak) or peak <= 1e-9:
            raise ValueError("该方向在装配参考位姿无法生成动作")
        weights = [float(value) / peak for value in column]

    targets = []
    for row, weight, (current, ramp) in zip(rows, weights, electrical):
        if abs(weight) <= 1e-9:
            targets.append((0.0,) * 5)
            continue
        signed = direction * row["extend_sign"] * weight
        try:
            target = WIRE_ROD.unpack(WIRE_ROD.pack(
                amplitude * signed, speed * signed, GROUP_ACCELERATION * abs(weight), current, ramp))
            current_ramp, = WIRE_FLOAT.unpack(WIRE_FLOAT.pack(target[3] / target[4]))
        except (OverflowError, ZeroDivisionError, struct.error):
            raise ValueError("六路开环参数超出板端数值范围") from None
        if not all(math.isfinite(value) and value != 0 for value in (*target, current_ramp)):
            raise ValueError("六路开环参数超出板端数值范围")
        targets.append(target)
    seconds, _ = group_timing(targets)
    if seconds + 0.3 > MAX_MOVE_MS / 1000:
        raise ValueError(f"预计运行时间超过板端 {MAX_MOVE_MS / 1000:g} 秒时限，请提高速度或减小电角度")
    duration_ms = min(MAX_MOVE_MS, math.ceil(1000 * (seconds + 1)))
    return targets, duration_ms


def parse_setting(value, label, maximum, unit):
    try:
        number = float(value)
        if 0 < number <= maximum:
            return number
    except (TypeError, ValueError, OverflowError):
        pass
    raise ValueError(f"{label}须大于 0 且不超过 {maximum} {unit}")


def save_settings(path, settings):
    path = Path(path)
    with tempfile.NamedTemporaryFile(mode="w", encoding="utf-8", dir=path.parent, delete=False) as stream:
        temporary = Path(stream.name)
        json.dump(settings, stream, ensure_ascii=False, indent=2)
        stream.write("\n")
    try:
        read_boards(temporary)
        temporary.replace(path)
    finally:
        temporary.unlink(missing_ok=True)


def text_number(value):
    return "—" if value is None else f"{value:+.2f}"


class OpenLoopPanel(ttk.Frame):
    def __init__(self, parent, app):
        super().__init__(parent, style="Workspace.TFrame", padding=(20, 18))
        self.app = app
        self.settings = {}
        self.record = None
        self.preset = tk.StringVar(value="Z 升降")
        self.direction = tk.StringVar(value="正向")
        self.amplitude = tk.StringVar(value="25")
        self.speed = tk.StringVar(value=f"{DEFAULT_SPEED:g}")
        self.timing = tk.StringVar()
        self.message = tk.StringVar()
        self.home_status = tk.StringVar(value="尚未设定本次会话起点")
        self.observation = tk.StringVar()
        self.action = ttk.Frame(self, style="Panel.TFrame", padding=16)
        self.action.pack(fill="x")
        ttk.Label(self.action, text="六路开环试验", style="Heading.TLabel").grid(row=0, column=0, columnspan=6, sticky="w")
        for column, (label, var, choices) in enumerate((
            ("平台方向", self.preset, tuple(PRESETS)), ("动作", self.direction, ("正向", "反向")),
            ("最大单杆电角 rad", self.amplitude, tuple(map(str, STEPS))),
        )):
            ttk.Label(self.action, text=label, style="Text.TLabel").grid(row=1, column=column, sticky="w", pady=(14, 4))
            field = ttk.Combobox(self.action, textvariable=var, values=choices, width=14,
                                 state="normal" if var is self.amplitude else "readonly")
            field.grid(
                row=2, column=column, sticky="w", padx=(0, 12))
            if var is self.amplitude:
                self.amplitude_field = field
        ttk.Label(self.action, text="最大单杆速度 rad/s", style="Text.TLabel").grid(
            row=1, column=3, sticky="w", pady=(14, 4))
        self.speed_field = ttk.Entry(self.action, textvariable=self.speed, width=14)
        self.speed_field.grid(row=2, column=3, sticky="w", padx=(0, 12))
        self.start_button = ttk.Button(self.action, text="启动本组", style="Start.TButton", command=self.start)
        self.start_button.grid(row=2, column=4, padx=(2, 8))
        self.settings_button = ttk.Button(self.action, text="板卡登记与参数", command=self.edit_settings)
        self.settings_button.grid(row=2, column=5)
        ttk.Label(self.action, textvariable=self.message, style="Caption.TLabel", wraplength=850).grid(
            row=3, column=0, columnspan=6, sticky="w", pady=(13, 0))
        ttk.Label(self.action, textvariable=self.timing, style="Caption.TLabel").grid(
            row=4, column=0, columnspan=6, sticky="w", pady=(4, 0))
        home = ttk.Frame(self.action, style="Panel.TFrame")
        home.grid(row=5, column=0, columnspan=6, sticky="w", pady=(10, 0))
        self.mark_home_button = ttk.Button(home, text="设为起点", command=self.mark_home, state="disabled")
        self.mark_home_button.pack(side="left", padx=(0, 8))
        self.return_home_button = ttk.Button(home, text="返回起点", command=self.return_home, state="disabled")
        self.return_home_button.pack(side="left", padx=(0, 12))
        ttk.Label(home, textvariable=self.home_status, style="Caption.TLabel", wraplength=620).pack(side="left")
        panel = ttk.Frame(self, style="Panel.TFrame", padding=12)
        panel.pack(fill="x", pady=(14, 0))
        cols = ("slot", "serial", "link", "preview", "target", "actual", "axis", "pwm", "fault")
        self.table = ttk.Treeview(panel, columns=cols, show="headings", height=6)
        for key, label, width in zip(cols, ("杆号", "板卡序列号", "连接", "预览 rad", "目标 rad", "累计 rad",
                                             "轴状态", "PWM", "诊断"), (52, 138, 125, 94, 94, 94, 76, 70, 190)):
            self.table.heading(key, text=label, anchor="w")
            self.table.column(key, width=width, minwidth=48, anchor="w")
        for slot in range(1, 7):
            self.table.insert("", "end", iid=str(slot), values=(slot, "—", "未连接"))
        self.table.pack(fill="x")
        trail = ttk.Frame(self, style="Panel.TFrame", padding=12)
        trail.pack(fill="x", pady=(14, 0))
        trail.columnconfigure(1, weight=1)
        ttk.Label(trail, text="现场观察", style="Text.TLabel").grid(row=0, column=0, padx=(0, 8))
        ttk.Entry(trail, textvariable=self.observation).grid(row=0, column=1, sticky="ew", padx=(0, 8))
        self.export_button = ttk.Button(trail, text="导出本次 CSV", command=self.export)
        self.export_button.grid(row=0, column=2)
        ttk.Label(self, textvariable=app.notice, style="Footer.TLabel", wraplength=900).pack(anchor="w", pady=(10, 0))
        for var in (self.preset, self.direction, self.amplitude, self.speed):
            var.trace_add("write", lambda *_: self.update_preview())
        self.preview, self.preview_error = None, ""

    def load(self):
        try:
            read_boards(self.app.args.boards)
            self.settings = json.loads(Path(self.app.args.boards).read_text(encoding="utf-8-sig"))
        except (OSError, ValueError, TypeError, KeyError, AttributeError) as error:
            self.settings = {}
            self.app.notice.set(f"读取板卡登记失败 · {error}")
        self.update_preview()

    def update_preview(self):
        try:
            self.preview = make_profile(self.app.config, self.settings, self.preset.get(),
                                        1 if self.direction.get() == "正向" else -1,
                                        self.amplitude.get(), self.speed.get())
            self.preview_error = ""
            seconds, peak = group_timing(self.preview[0])
            self.timing.set(f"预计运行 {seconds:.2f} s · 最大预计电角速度 {peak:.2f} rad/s")
        except (ValueError, KeyError, TypeError) as error:
            self.preview, self.preview_error = None, str(error)
            self.timing.set("")

    def start(self):
        if self.app.closing or self.app.link is None or self.preview is None:
            return
        targets, duration = self.preview
        try:
            if not self.app.link.run(targets, duration, action=self.preset.get(), direction=self.direction.get()):
                raise ValueError("六路状态刚刚改变，请核对连接")
        except (OSError, ValueError, RuntimeError) as error:
            self.app.notice.set(str(error))
            return
        self.app.notice.set("")
        self.observation.set("")
        self.record = dict(started=datetime.now().isoformat(timespec="seconds"), preset=self.preset.get(),
                           direction=self.direction.get(), goals=targets, sample=None)

    def mark_home(self):
        if not self.app.closing and self.app.link is not None:
            accepted = self.app.link.mark_home()
            self.app.notice.set("" if accepted else "六路状态已变化，确认待机后再设为起点")

    def return_home(self):
        link = self.app.link
        if self.app.closing or link is None:
            return
        sample = link.snapshot()
        if not sample.get("ready") or not sample.get("home_marked") or not sample.get("home_steps"):
            self.app.notice.set("当前无法返回起点，请核对六路就绪状态和起点记录")
            return
        if sample.get("home_faulted") and not messagebox.askyesno(
                "故障后返回起点", "请在现场确认故障停机后平台没有滑移。确认后按记录返回起点？",
                default=messagebox.NO, parent=self.winfo_toplevel()):
            return
        if not self.app.closing and self.app.link is link:
            accepted = link.return_home()
            self.app.notice.set("" if accepted else "当前无法返回起点，请核对六路就绪状态和起点记录")

    def paint(self, sample):
        single_run = bool(sample.get("run_serial"))
        returning = bool(sample.get("returning"))
        home_steps = sample.get("home_steps", 0)
        home_marked = bool(sample.get("home_marked"))
        state = sample.get("state", "offline") if not single_run else "idle"
        rows = {row["slot"]: row for row in sample.get("boards", ())}
        registered = sum(bool(row.get("serial")) for row in rows.values())
        connected = sum(bool(row.get("connected")) for row in rows.values())
        transport = self.app.open_transport
        self.app.summary.set(f"{transport} 自动连接 · 开环 · 已登记 {registered}/6 · 已连接 {connected}/6")
        details = (("正在进行单杆试验" if sample.get("busy") else "") if single_run else sample.get("reason"),
                   self.preview_error)
        reason = " · ".join(dict.fromkeys(detail for detail in details if detail))
        if sample.get("unregistered"):
            reason += "  待登记 USB · " + "、".join(sample["unregistered"])
        self.message.set(f"{STATES.get(state, state)}  {reason}")
        for slot in range(1, 7):
            row = rows.get(slot, {})
            configured = self.settings.get("boards", [{}] * 6)[slot - 1].get("serial")
            link = row.get("transport_detail") or ("未连接" if configured else "待登记")
            if transport == "TCP" and configured:
                link = row.get("port") or link
            armed = ("使能" if row.get("armed") else "关闭") if row.get("connected") and row.get("axis_state") is not None else "—"
            proposed = self.preview[0][slot - 1][0] if self.preview else None
            self.table.item(str(slot), values=(slot, row.get("serial") or configured or "—", link,
                text_number(proposed), text_number(row.get("target_rad")), text_number(row.get("travelled_rad")),
                row.get("axis_state") if row.get("axis_state") is not None else "—", armed, row.get("fault") or "—"))
        if not single_run and not returning and self.record and (
                state in ACTIVE or (state in ("complete", "stopped", "fault") and self.record["sample"] is None)
                or (self.record["sample"] and self.record["sample"].get("state") in ACTIVE)):
            self.record["sample"] = sample
        ready = sample.get("ready") and not sample.get("busy") and not self.app.closing
        self.start_button.state(["!disabled"] if ready and self.preview else ["disabled"])
        self.mark_home_button.state(["!disabled"] if ready else ["disabled"])
        self.return_home_button.state(["!disabled"] if ready and home_marked and home_steps else ["disabled"])
        home_detail = sample.get("home_notice") or ("本次会话起点已设定" if home_marked else "尚未设定本次会话起点")
        if home_marked and home_steps:
            home_detail += f" · 待撤回 {home_steps} 段"
        self.home_status.set(home_detail)
        input_state = "disabled" if sample.get("busy") or self.app.closing else "!disabled"
        self.amplitude_field.state([input_state])
        self.speed_field.state([input_state])
        self.settings_button.state(["disabled"] if sample.get("busy") or self.app.closing else ["!disabled"])
        self.export_button.state(["!disabled"] if self.record and self.record["sample"] else ["disabled"])

    def edit_settings(self):
        if self.app.link and self.app.link.snapshot().get("busy"):
            return
        dialog = tk.Toplevel(self)
        dialog.title("板卡登记与开环参数")
        dialog.transient(self.winfo_toplevel())
        dialog.grab_set()
        frame = ttk.Frame(dialog, padding=16)
        frame.pack(fill="both", expand=True)
        headers = ("板卡序列号", "伸出符号", "电流 A", "建流 s")
        keys = ("serial", "extend_sign", "current_a", "ramp_s")
        for column, title in enumerate(headers, 1):
            ttk.Label(frame, text=title).grid(row=0, column=column, sticky="w", padx=5)
        ethernet = self.app.open_transport == "TCP"
        if ethernet:
            ttk.Label(frame, text="网口地址").grid(row=0, column=5, sticky="w", padx=5)
        current = self.settings.get("boards", [{"slot": slot, "serial": ""} for slot in range(1, 7)])
        available = self.app.sample.get("unregistered", ())
        fields = []
        for slot, row in enumerate(current, 1):
            ttk.Label(frame, text=f"杆 {slot}").grid(row=slot, column=0)
            if ethernet:
                address, port = board_address(slot)
                ttk.Label(frame, text=f"{address}:{port}").grid(row=slot, column=5, sticky="w", padx=5)
            values = [tk.StringVar(value=str(row.get(key, ""))) for key in keys]
            fields.append(values)
            def clear_actuator_values(*_, fields=values):
                for field in fields[1:]:
                    field.set("")

            values[0].trace_add("write", clear_actuator_values)
            for column, variable in enumerate(values, 1):
                ttk.Entry(frame, textvariable=variable, width=18 if column == 1 else 11).grid(
                    row=slot, column=column, padx=5, pady=3)
        reference = tk.StringVar(value=str(self.settings.get("open_loop_reference_height_mm") or ""))
        ttk.Label(frame, text="装配参考高度 mm").grid(row=7, column=0, columnspan=2, sticky="w", pady=(8, 0))
        ttk.Entry(frame, textvariable=reference, width=12).grid(row=7, column=2, sticky="w", pady=(8, 0))
        status = tk.StringVar(value="按物理杆号录入。参考高度留空时先做对称升降。" +
                             (" 待登记 · " + "、".join(available) if available else ""))
        ttk.Label(frame, textvariable=status, wraplength=540).grid(row=8, column=0, columnspan=5, sticky="w", pady=8)

        def save():
            if self.app.link and self.app.link.snapshot().get("busy"):
                status.set("请先确认正在进行的试验已停止")
                return
            try:
                settings = deepcopy(self.settings)
                settings["boards"] = []
                for slot, (old, entries) in enumerate(zip(current, fields), 1):
                    serial, sign, amps, ramp = (entry.get().strip() for entry in entries)
                    row = {**old, "slot": slot, "serial": serial.upper()}
                    for key, value, parse in zip(keys[1:], (sign, amps, ramp), (int, float, float)):
                        if value:
                            row[key] = parse(value)
                        else:
                            row.pop(key, None)
                    if sign and row["extend_sign"] not in (-1, 1):
                        raise ValueError(f"杆 {slot} 伸出符号仅可填 +1 或 -1")
                    for key in keys[2:]:
                        if key in row and (not math.isfinite(row[key]) or row[key] <= 0):
                            raise ValueError(f"杆 {slot} 的电流和建流时间须为正数")
                    settings["boards"].append(row)
                height = float(reference.get()) if reference.get().strip() else None
                if height is not None and (not math.isfinite(height) or height <= 0):
                    raise ValueError("参考高度须为正数")
                settings["open_loop_reference_height_mm"] = height
                save_settings(self.app.args.boards, settings)
            except (OSError, TypeError, ValueError) as error:
                status.set(str(error))
                return
            dialog.destroy()
            self.app.switch_view()

        ttk.Button(frame, text="保存并重新连接", command=save).grid(row=9, column=3, columnspan=2, sticky="e")

    def export(self):
        if not self.record or not self.record["sample"]:
            return
        path = filedialog.asksaveasfilename(parent=self, defaultextension=".csv", initialfile="开环试验.csv",
                                            filetypes=[("CSV", "*.csv")])
        if not path:
            return
        sample = self.record["sample"]
        try:
            with open(path, "w", encoding="utf-8-sig", newline="") as stream:
                writer = csv.writer(stream)
                writer.writerow(("时间", "动作", "方向", "杆号", "序列号", "组号", "计划 rad", "累计 rad", "进入开环 tick ms",
                                 "轴状态", "PWM", "通道结果", "故障", "整组状态", "现场观察"))
                for row in sample.get("boards", ()):
                    writer.writerow((self.record["started"], self.record["preset"], self.record["direction"], row["slot"],
                        row.get("serial"), row.get("epoch"), self.record["goals"][row["slot"] - 1][0], row.get("travelled_rad"),
                        row.get("started_tick"), row.get("axis_state"), row.get("armed"), row.get("outcome"), row.get("fault"),
                        sample.get("state"), self.observation.get()))
        except OSError as error:
            self.app.notice.set(str(error))
            return
        self.app.notice.set(f"已导出 · {path}")
