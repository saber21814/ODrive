"""Decode, persist and export open-loop fault records."""

from copy import deepcopy
import csv
from datetime import date, datetime
from hashlib import sha256
from io import StringIO
import json
import math
from pathlib import Path
from queue import Queue
import re
import tempfile
from threading import Event, Lock, Thread
import tkinter as tk
from tkinter import filedialog, ttk
from zipfile import ZIP_DEFLATED, ZipFile


FAULT_NAMES = {
    "system": ("系统", {
        0x1: "控制迭代丢失（CONTROL_ITERATION_MISSED）",
        0x2: "母线欠压（DC_BUS_UNDER_VOLTAGE）",
        0x4: "母线过压（DC_BUS_OVER_VOLTAGE）",
        0x8: "母线回生过流（DC_BUS_OVER_REGEN_CURRENT）",
        0x10: "母线供电过流（DC_BUS_OVER_CURRENT）",
        0x20: "制动死区违规（BRAKE_DEADTIME_VIOLATION）",
        0x40: "制动占空比无效（BRAKE_DUTY_CYCLE_NAN）",
        0x80: "制动电阻阻值无效（INVALID_BRAKE_RESISTANCE）",
    }),
    "axis": ("轴", {
        0x1: "轴状态不允许（INVALID_STATE）",
        0x40: "电机故障汇总（MOTOR_FAILED）",
        0x80: "无传感估算故障（SENSORLESS_ESTIMATOR_FAILED）",
        0x100: "编码器故障汇总（ENCODER_FAILED）",
        0x200: "控制器故障汇总（CONTROLLER_FAILED）",
        0x800: "轴看门狗超时（WATCHDOG_TIMER_EXPIRED）",
        0x1000: "触发最小限位",
        0x2000: "触发最大限位",
        0x4000: "收到急停请求",
        0x20000: "回零缺少限位",
        0x40000: "轴过温",
        0x80000: "当前位置未知",
    }),
    "motor": ("电机", {
        0x1: "相电阻超范围",
        0x2: "相电感超范围",
        0x8: "门极驱动故障（DRV_FAULT）",
        0x10: "电流控制超时",
        0x80: "调制幅值过大",
        0x400: "电流采样饱和",
        0x1000: "超过电机电流限制（CURRENT_LIMIT_VIOLATION）",
        0x10000: "调制值无效",
        0x20000: "电机温度过高",
        0x40000: "功率管温度过高",
        0x80000: "定时器更新丢失",
        0x100000: "电流测量不可用",
        0x200000: "电机控制器故障汇总",
        0x400000: "电机母线电流超范围",
        0x800000: "制动电阻回路未就绪",
        0x1000000: "系统故障引发电机停机（SYSTEM_LEVEL）",
        0x2000000: "控制时序异常",
        0x4000000: "电角估计未知",
        0x8000000: "电角速度未知",
        0x10000000: "转矩未知",
        0x20000000: "电流指令未知",
        0x40000000: "电流测量未知",
        0x80000000: "母线电压未知",
        0x100000000: "电压指令未知",
        0x200000000: "控制增益未知",
        0x400000000: "控制器正在初始化",
        0x800000000: "三相不平衡",
    }),
    "encoder": ("编码器", {
        0x1: "增益不稳定",
        0x2: "编码器分辨率与极对数不匹配",
        0x4: "无响应",
        0x8: "模式不支持",
        0x10: "霍尔状态非法",
        0x20: "未找到索引",
        0x40: "SPI 超时",
        0x80: "SPI 通信失败",
        0x100: "SPI 编码器未就绪",
        0x200: "霍尔未校准",
        0x400: "I²C 通信失败",
        0x800: "磁铁检测异常",
        0x1000: "编码器未就绪",
        0x2000: "I²C 读数无效",
    }),
    "controller": ("控制器", {
        0x1: "超速",
        0x2: "输入模式无效",
        0x4: "控制增益不稳定",
        0x8: "镜像轴无效",
        0x10: "负载编码器无效",
        0x20: "估计值无效",
        0x40: "循环范围无效",
        0x80: "检测到失步（SPINOUT_DETECTED）",
    }),
    "platform": ("平台", {
        0x1: "停止锁存",
        0x2: "原生控制异常",
        0x4: "传感器异常",
        0x8: "心跳中断",
        0x10: "杆长超范围",
        0x20: "速度超范围",
        0x40: "力超范围",
        0x80: "数值无效",
        0x100: "停止超时",
        0x200: "回程超时",
        0x400: "目标已过期",
        0x800: "板端汇总故障，具体原因未确认",
    }),
    "driver": ("驱动器", {
        0x1: "C 相下桥过流",
        0x2: "C 相上桥过流",
        0x4: "B 相下桥过流",
        0x8: "B 相上桥过流",
        0x10: "A 相下桥过流",
        0x20: "A 相上桥过流",
        0x40: "过温预警",
        0x80: "过温关断",
        0x100: "PVDD 欠压",
        0x200: "GVDD 欠压",
        0x400: "驱动器故障汇总",
        0x800000: "GVDD 过压",
    }),
}
SUMMARY_BITS = {"axis": 0x340, "motor": 0x1200000, "platform": 0x800, "driver": 0x400}
ROLES = {
    "first_reported": "首批异常",
    "group_stopped": "随组停止",
    "stop_unconfirmed": "停止未确认",
    "participant": "参与通道",
}
KINDS = {"single": "单杆", "group": "六路联动", "monitor": "监测对照"}
ID_PATTERN = re.compile(r"[a-zA-Z0-9_-]{1,64}")
MONITOR_FOLDER = "监测数据"
MONITOR_SAMPLE_FIELDS = (
    "started_s", "ended_s", "uptime_ms", "ia_a", "ib_a", "ic_a", "id_command_a", "iq_command_a",
    "id_a", "iq_a", "voltage_v", "ibus_a", "axis_state", "pwm_enabled", "system_error",
    "axis_error", "motor_error", "driver_error", "brake_armed", "brake_saturated",
    "effective_current_limit_a",
)


def _raw_mask(value):
    try:
        number = int(value, 0) if isinstance(value, str) else int(value)
    except (TypeError, ValueError, OverflowError):
        return 0
    return max(0, number)


def classify_faults(raw):
    """Return decoded causes without mistaking aggregate bits for root failures."""
    decoded, summaries = [], []
    for name, (source, flags) in FAULT_NAMES.items():
        mask = _raw_mask(raw.get(name))
        if not mask:
            continue
        if name == "driver" and not (_raw_mask(raw.get("motor")) & 0x8):
            # A nonzero last_drv_fault alone may predate the current run.
            continue
        if name == "driver" and mask == 0x8007FF:
            decoded.append("驱动器：有效故障位全为 1，请核对驱动供电和通信")
            continue
        for bit, label in flags.items():
            if mask & bit:
                destination = summaries if SUMMARY_BITS.get(name, 0) & bit else decoded
                destination.append(f"{source}：{label}")
                mask &= ~bit
        if mask:
            decoded.append(f"{source}：未知故障位 0x{mask:X}")
    return decoded or summaries


def rod_reason(rod):
    if rod.get("role") == "group_stopped":
        return "随组停止"
    return "；".join(classify_faults(rod.get("faults") or {})) or rod.get("reason") or (
        "具体原因未确认" if rod.get("role") == "first_reported" else ROLES.get(rod.get("role"), ""))


def _confirmed(value):
    return {True: "已确认停止", False: "停止未确认"}.get(value, "")


def _sanitize(value):
    if isinstance(value, dict):
        return {key: _sanitize(item) for key, item in value.items()}
    if isinstance(value, (tuple, list)):
        return [_sanitize(item) for item in value]
    if isinstance(value, float) and not math.isfinite(value):
        return None
    return value


def _atomic_write(path, write):
    with tempfile.NamedTemporaryFile(dir=path.parent, delete=False) as stream:
        temporary = Path(stream.name)
    try:
        write(temporary)
        temporary.replace(path)
    finally:
        temporary.unlink(missing_ok=True)


def _json_text(event):
    return json.dumps(event, ensure_ascii=False, allow_nan=False, indent=2) + "\n"


def _monitor_trace_paths(directory, record_id):
    if not isinstance(record_id, str) or not ID_PATTERN.fullmatch(record_id):
        raise ValueError("监测记录编号无效")
    folder = Path(directory) / MONITOR_FOLDER
    return folder / f"{record_id}.csv", folder / f"{record_id}.json"


def _monitor_csv(rows, begin_s):
    output = StringIO(newline="")
    # Keep common channels in fixed order and retain any additional fields.
    fixed = ("elapsed_s", *MONITOR_SAMPLE_FIELDS)
    extras = sorted({key for row in rows for key in row} - set(fixed))
    writer = csv.DictWriter(output, fieldnames=(*fixed, *extras))
    writer.writeheader()
    for row in rows:
        values = {key: json.dumps(value, ensure_ascii=False, allow_nan=False)
                  if isinstance(value, (dict, list)) else value for key, value in row.items()}
        started_s = row.get("started_s")
        values["elapsed_s"] = (round(started_s - begin_s, 9)
                               if isinstance(started_s, (int, float)) and isinstance(begin_s, (int, float)) else None)
        writer.writerow(values)
    return output.getvalue().encode("utf-8-sig")


def write_monitor_trace(directory, record_id, trace):
    """Write USB samples and publish their metadata only after the CSV is complete."""
    samples_path, metadata_path = _monitor_trace_paths(directory, record_id)
    metadata = _sanitize(trace["metadata"])
    samples = _sanitize(list(trace["samples"]))
    content = _monitor_csv(samples, metadata.get("begin_s"))
    metadata.update(record_id=record_id, csv_sha256=sha256(content).hexdigest(), sample_count=len(samples))
    manifest = _json_text(metadata)
    samples_path.parent.mkdir(parents=True, exist_ok=True)
    _atomic_write(samples_path, lambda temporary: temporary.write_bytes(content))
    _atomic_write(metadata_path, lambda temporary: temporary.write_text(manifest, encoding="utf-8"))


def _monitor_trace_entries(directory, record_id):
    samples_path, metadata_path = _monitor_trace_paths(directory, record_id)
    try:
        manifest = metadata_path.read_bytes()
        metadata = json.loads(manifest)
        if not isinstance(metadata, dict) or metadata.get("record_id") != record_id:
            return ()
        content = samples_path.read_bytes()
    except (OSError, ValueError):
        return ()
    # Also catches a partial replacement of an existing trace during export.
    if metadata.get("csv_sha256") != sha256(content).hexdigest():
        return ()
    return ((samples_path.name, content), (metadata_path.name, manifest))


def _filter_dates(start, end):
    dates = tuple(value.strip() if isinstance(value, str) else value for value in (start, end))
    earliest, latest = (date.fromisoformat(value) if isinstance(value, str) and value else value or None
                        for value in dates)
    if earliest is not None and latest is not None and earliest > latest:
        raise ValueError("起始日期不能晚于结束日期")
    return earliest, latest


class FaultHistory:
    """Write deferred snapshots to individual records, replacing enrichments atomically."""

    def __init__(self, directory):
        self.directory = Path(directory)
        self.error = ""
        self.load_errors = 0
        self._queue = Queue()
        self._lock = Lock()
        self._closed = False
        self._writer = Thread(target=self._write, name="fault-history", daemon=True)
        self._writer.start()

    def submit(self, event):
        try:
            if not ID_PATTERN.fullmatch(event["id"]):
                raise ValueError("记录编号无效")
            datetime.fromisoformat(event["timestamp"])
            snapshot = deepcopy(event)
        except (KeyError, ValueError, TypeError) as error:
            self.error = f"故障记录未保存 · {error}"
            return False
        with self._lock:
            if self._closed:
                return False
            self._queue.put(snapshot)
        return True

    def flush(self, timeout=None):
        marker = Event()
        with self._lock:
            closed = self._closed
            if not closed:
                self._queue.put(marker)
        if closed:
            self._writer.join(timeout)
            return not self._writer.is_alive()
        return marker.wait(timeout)

    def close(self):
        with self._lock:
            if not self._closed:
                self._closed = True
                self._queue.put(None)
        self._writer.join()

    def _write(self):
        while True:
            item = self._queue.get()
            if item is None:
                return
            if isinstance(item, Event):
                item.set()
                continue
            try:
                self.directory.mkdir(parents=True, exist_ok=True)
                path = self.directory / f"{item['id']}.json"
                content = _json_text(_sanitize(item))
                _atomic_write(path, lambda temporary: temporary.write_text(content, encoding="utf-8"))
            except (OSError, ValueError, TypeError) as error:
                self.error = f"故障记录未保存 · {error}"

    def records(self, start=None, end=None):
        earliest, latest = _filter_dates(start, end)
        matches = []
        self.load_errors = 0
        for path in self.directory.glob("*.json"):
            try:
                event = json.loads(path.read_text(encoding="utf-8"))
                if event["id"] != path.stem or not ID_PATTERN.fullmatch(event["id"]):
                    raise ValueError("记录编号不匹配")
                recorded_at = datetime.fromisoformat(event["timestamp"])
                day = recorded_at.date()
                if (earliest is None or earliest <= day) and (latest is None or day <= latest):
                    matches.append((recorded_at.timestamp(), event))
            except (OSError, ValueError, KeyError, TypeError, OverflowError):
                self.load_errors += 1
        matches.sort(key=lambda pair: pair[0], reverse=True)
        return [event for _, event in matches]

    def export(self, path, start=None, end=None):
        events = self.records(start, end)
        if not events:
            return 0

        def write_zip(temporary):
            with ZipFile(temporary, "w", ZIP_DEFLATED) as archive:
                archive.writestr("故障汇总.csv", _summary_csv(events))
                for event in events:
                    archive.writestr(f"原始记录/{event['id']}.json", _json_text(event))
                    for name, content in _monitor_trace_entries(self.directory, event["id"]):
                        archive.writestr(f"{MONITOR_FOLDER}/{name}", content)

        _atomic_write(Path(path), write_zip)
        return len(events)


def _summary_csv(events):
    output = StringIO(newline="")
    writer = csv.writer(output)
    writer.writerow(("记录编号", "时间", "试验", "传输", "动作", "方向", "批次", "杆号", "序列号",
                     "通道结果", "诊断", "停机状态", "整组提示", "累计电角 rad", "指令参数",
                     *(f"{source}故障码" for source, _ in FAULT_NAMES.values())))
    for event in events:
        for rod in event.get("rods") or [{}]:
            faults = rod.get("faults") or {}
            writer.writerow((event["id"], event["timestamp"], KINDS.get(event.get("kind"), event.get("kind")),
                             event.get("transport"), event.get("action"), event.get("direction"), event.get("batch"),
                             rod.get("slot"), rod.get("serial"), ROLES.get(rod.get("role")), rod_reason(rod),
                             _confirmed(rod.get("stop_confirmed", event.get("stop_confirmed"))),
                             event.get("reason"), rod.get("travelled_rad"),
                             json.dumps(rod["command"], ensure_ascii=False) if "command" in rod else "",
                             *(f"0x{_raw_mask(faults[name]):X}" if faults.get(name) is not None else ""
                               for name in FAULT_NAMES)))
    return output.getvalue().encode("utf-8-sig")


class FaultHistoryDialog(tk.Toplevel):
    def __init__(self, parent, history):
        super().__init__(parent)
        self.title("故障记录")
        self.transient(parent)
        self.minsize(780, 420)
        self.history = history
        self.events = {}
        self.start_date = tk.StringVar()
        self.end_date = tk.StringVar()
        self.notice = tk.StringVar()
        self._build()
        self.refresh()
        self.grab_set()

    def _build(self):
        frame = ttk.Frame(self, padding=16)
        frame.pack(fill="both", expand=True)
        filters = ttk.Frame(frame)
        filters.pack(fill="x", pady=(0, 8))
        for label, value in (("起始日期", self.start_date), ("结束日期", self.end_date)):
            ttk.Label(filters, text=label).pack(side="left", padx=(0, 5))
            ttk.Entry(filters, textvariable=value, width=13).pack(side="left", padx=(0, 10))
        ttk.Label(filters, text="YYYY-MM-DD · 留空不限").pack(side="left")
        ttk.Button(filters, text="刷新", command=self.refresh).pack(side="left", padx=8)
        ttk.Button(filters, text="导出故障包", command=self.export).pack(side="right")

        columns = ("date", "action", "reason", "stop")
        rows = ttk.Frame(frame)
        rows.pack(fill="both", expand=True)
        self.table = ttk.Treeview(rows, columns=columns, show="headings", height=8, selectmode="browse")
        scrollbar = ttk.Scrollbar(rows, orient="vertical", command=self.table.yview)
        self.table.configure(yscrollcommand=scrollbar.set)
        scrollbar.pack(side="right", fill="y")
        self.table.pack(side="left", fill="both", expand=True)
        for column, name, width in zip(columns, ("时间", "试验动作", "首先报告 / 结果", "停机"), (188, 130, 328, 92)):
            self.table.heading(column, text=name, anchor="w")
            self.table.column(column, width=width, minwidth=80, stretch=column == "reason", anchor="w")
        self.table.bind("<<TreeviewSelect>>", self._show_selected)

        details = ttk.Frame(frame)
        details.pack(fill="both", expand=True, pady=8)
        self.detail = tk.Text(details, height=9, wrap="word", state="disabled")
        detail_scrollbar = ttk.Scrollbar(details, orient="vertical", command=self.detail.yview)
        self.detail.configure(yscrollcommand=detail_scrollbar.set)
        detail_scrollbar.pack(side="right", fill="y")
        self.detail.pack(side="left", fill="both", expand=True)
        ttk.Label(frame, textvariable=self.notice, wraplength=750).pack(anchor="w")

    def _dates(self):
        return self.start_date.get().strip(), self.end_date.get().strip()

    def refresh(self):
        try:
            events = self.history.records(*self._dates())
        except (OSError, ValueError) as error:
            self.notice.set(f"无法读取故障记录 · {error}")
            return
        selected = self.table.selection()
        self.table.delete(*self.table.get_children())
        self.events = {event["id"]: event for event in events}
        for event in events:
            first = [f"{rod.get('slot') or '单'}号 · {rod_reason(rod)}"
                     for rod in (event.get("rods") or ()) if rod.get("role") == "first_reported"]
            action = event.get("action") or KINDS.get(event.get("kind"), "")
            if event.get("kind") == "monitor" and event.get("action"):
                action = f"监测对照 · {action}"
            self.table.insert("", "end", iid=event["id"],
                              values=(event["timestamp"], action,
                                      "；".join(first) or event.get("reason"), _confirmed(event.get("stop_confirmed"))))
        if events:
            target = selected[0] if selected and selected[0] in self.events else events[0]["id"]
            self.table.selection_set(target)
            self.table.see(target)
        self._show_selected()
        notes = [f"{len(events)} 条记录"]
        if self.history.load_errors:
            notes.append(f"{self.history.load_errors} 份文件无法读取")
        if self.history.error:
            notes.append(self.history.error)
        self.notice.set(" · ".join(notes))

    def _show_selected(self, _event=None):
        selected = self.table.selection()
        event = self.events.get(selected[0]) if selected else None
        lines = []
        if event:
            lines.append(event.get("reason") or KINDS.get(event.get("kind"), "故障记录"))
            samples_path, metadata_path = _monitor_trace_paths(self.history.directory, event["id"])
            if metadata_path.is_file() and samples_path.is_file():
                lines.append("包含 USB 详细监测数据，随记录导出")
            for rod in event.get("rods") or ():
                lines.append(f"{rod.get('slot') or '单'}号 {rod.get('serial', '')} · "
                             f"{ROLES.get(rod.get('role'), '')} · {rod_reason(rod)}")
                if rod.get("faults"):
                    raw = (f"{source} 0x{_raw_mask(rod['faults'][name]):X}"
                           for name, (source, _) in FAULT_NAMES.items() if rod["faults"].get(name) is not None)
                    lines.append(" · ".join(raw))
                if rod.get("details"):
                    lines.append(json.dumps(rod["details"], ensure_ascii=False, indent=2))
        self.detail.configure(state="normal")
        self.detail.delete("1.0", "end")
        self.detail.insert("1.0", "\n".join(lines))
        self.detail.configure(state="disabled")

    def export(self):
        try:
            _filter_dates(*self._dates())
        except ValueError as error:
            self.notice.set(f"无法导出 · {error}")
            return
        path = filedialog.asksaveasfilename(parent=self, defaultextension=".zip", initialfile="故障记录.zip",
                                            filetypes=[("ZIP", "*.zip")])
        if path:
            try:
                count = self.history.export(path, *self._dates())
            except (OSError, ValueError) as error:
                self.notice.set(f"无法导出故障包 · {error}")
            else:
                self.notice.set(f"已导出 {count} 条记录 · {path}" if count else "所选日期没有故障记录")


def show_fault_history(parent, history):
    window = getattr(parent, "_fault_history_dialog", None)
    if window is not None and window.winfo_exists():
        window.refresh()
        window.lift()
        return window
    parent._fault_history_dialog = FaultHistoryDialog(parent, history)
    return parent._fault_history_dialog
