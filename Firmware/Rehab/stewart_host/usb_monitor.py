"""Collect read-only native USB samples outside the motion and Tk threads."""

from collections import deque
import json
import math
from pathlib import Path
from queue import Empty, Full, Queue, SimpleQueue
import subprocess
import sys
from threading import Event, Lock, Thread
from time import perf_counter

from fault_history import write_monitor_trace
from usb_provision import _tools_path


PRE_ROLL = 1.0
TAIL = 1.0
MAX_SAMPLES = 28_000
MAX_EXPECTED_GAP_S = 0.15
PEAK_FIELDS = ("ia_a", "ib_a", "ic_a", "id_a", "iq_a", "voltage_v", "ibus_a")


class UsbMonitor:
    def __init__(self, history):
        self.history = history
        self.commands, self.incoming = SimpleQueue(), Queue(maxsize=256)
        self.wake, self.lock = Event(), Lock()
        self.serial, self.repo = "", None
        self.state, self.message = "off", ""
        self.child, self.generation = None, 0
        self.connected = False
        self.last_rx = self.retry_at = 0.0
        self.static = {}
        self.ring = deque(maxlen=64)
        self.batch = {}
        self.display_key = None
        self.last_success = None
        self.latest, self.peaks = {}, {}
        self.save_notice = ""
        self.closed = False
        self._publish()
        self.thread = Thread(target=self._loop, name="stewart-usb-monitor", daemon=True)
        self.thread.start()

    def configure(self, serial, repo=None):
        self.notify("configure", serial=serial, repo=repo)

    def release(self):
        released = Event()
        self.notify("configure", serial="", repo=None, released=released)
        return released

    def notify(self, event_type, **values):
        if not self.closed:
            self.commands.put((event_type, values))
            self.wake.set()

    def snapshot(self):
        with self.lock:
            return {**self.view, "latest": dict(self.view["latest"]), "peaks": dict(self.view["peaks"])}

    def save_latest(self):
        if self.closed or not self.snapshot()["last_success"]:
            return False
        self.notify("save")
        return True

    def close(self):
        self.notify("close")
        self.closed = True
        self.thread.join(2)

    def _publish(self):
        rate = 0.0
        if self.connected and len(self.ring) >= 2:
            window = self.ring[-1]["started_s"] - self.ring[0]["started_s"]
            if window > 0:
                rate = (len(self.ring) - 1) / window
        with self.lock:
            message = " · ".join(part for part in (self.message, self.save_notice) if part)
            self.view = dict(serial=self.serial, state=self.state, message=message,
                             rate_hz=rate, latest=self.latest, peaks=self.peaks.copy(),
                             last_success=self.last_success is not None)

    def _launch(self, now):
        try:
            worker = Path(__file__).with_name("usb_monitor_worker.py")
            self.child = subprocess.Popen(
                [sys.executable, "-B", str(worker), str(_tools_path(self.repo)), self.serial],
                stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, encoding="utf-8", errors="replace",
                creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0),
            )
        except (OSError, RuntimeError, ValueError) as exc:
            self.state, self.message = "interrupted", str(exc)
            self.retry_at = now + 1.0
            return
        self.generation += 1
        self.last_rx = now
        self.connected = False
        Thread(target=self._read_lines, args=(self.child.stdout, self.generation), daemon=True,
               name="stewart-usb-monitor-pipe").start()

    def _read_lines(self, pipe, generation):
        with pipe:
            for line in pipe:
                try:
                    self.incoming.put_nowait((generation, json.loads(line)))
                    self.wake.set()
                except (ValueError, Full):
                    continue

    def _disconnect(self, message):
        child, self.child = self.child, None
        if child is not None and child.poll() is None:
            try:
                child.terminate()
                child.wait(timeout=0.3)
            except subprocess.TimeoutExpired:
                try:
                    child.kill()
                    child.wait(timeout=0.3)
                except (OSError, subprocess.TimeoutExpired):
                    pass
            except OSError:
                pass
        self.connected = False
        self.generation += 1
        self.ring.clear()
        self.latest = {}
        for trace in self.batch.values():
            if trace["metadata"]["serial"] == self.serial and not trace["closed_usb"]:
                trace["closed_usb"] = True
                trace["metadata"]["usb_interruption"] = message
        self.static = {}
        self.state, self.message = "interrupted", message
        self.retry_at = perf_counter() + 1.0

    def _receive(self, generation, record):
        if generation != self.generation or not isinstance(record, dict):
            return
        kind = record.get("type")
        if kind == "error":
            self._disconnect(str(record.get("message") or "USB 采样中断"))
            return
        if record.get("serial") != self.serial:
            self._disconnect("监测返回的 USB 序列号不匹配")
            return
        self.last_rx = perf_counter()
        if kind == "connected":
            self.static = record.get("static") or {}
            for trace in self.batch.values():
                meta = trace["metadata"]
                if meta["serial"] == self.serial and not trace["closed_usb"] and not meta["static_at_connect"]:
                    meta["static_at_connect"] = self.static.copy()
            self.connected = True
            self.state, self.message = "connected", "已连接 USB · 等待采样"
            return
        if kind != "sample" or not self.connected:
            return
        sample = record.get("sample")
        if (not isinstance(sample, dict) or not isinstance(sample.get("started_s"), (int, float))
                or not math.isfinite(sample["started_s"])):
            return
        old_tick, tick = self.latest.get("uptime_ms"), sample.get("uptime_ms")
        if isinstance(old_tick, int) and isinstance(tick, int) and ((tick - old_tick) & 0xFFFFFFFF) >= 0x80000000:
            self._disconnect("检测到板卡重启，已保留重启前的数据")
            return
        self.ring.append(sample)
        self.latest = sample
        self.state, self.message = "sampling", "USB 采样中"
        active = False
        for key, trace in self.batch.items():
            meta = trace["metadata"]
            if (trace["closed_usb"] or meta["serial"] != self.serial
                    or sample["started_s"] < meta["begin_s"] - PRE_ROLL
                    or sample["started_s"] > trace["until"]):
                continue
            if len(trace["samples"]) == MAX_SAMPLES:
                meta["truncated"] = True
                continue
            trace["samples"].append(sample)
            if key == self.display_key:
                active = True
        if active:
            for field in PEAK_FIELDS:
                value = sample.get(field)
                if isinstance(value, (int, float)):
                    self.peaks[field] = max(self.peaks.get(field, 0.0), abs(value))

    def _begin(self, values):
        board = next((b for b in values["boards"] if b["serial"] == self.serial), None)
        if not self.serial or board is None:
            return
        meta = {k: v for k, v in values.items() if k not in ("boards", "key")}
        meta.update(board, static_at_connect=self.static.copy())
        rows = [sample for sample in self.ring if sample["started_s"] >= meta["begin_s"] - PRE_ROLL]
        self.batch[values["key"]] = dict(metadata=meta, samples=rows, until=float("inf"), closed_usb=False)
        self.display_key = values["key"]
        self.last_success = None
        self.peaks.clear()
        self.save_notice = ""

    def _command(self, action, values):
        if action == "configure":
            identity = values["serial"], values["repo"]
            if identity != (self.serial, self.repo):
                self._disconnect("USB 监测已切换或关闭")
                self.serial, self.repo = identity
                self.peaks.clear()
                self.save_notice = ""
                self.retry_at = 0.0
                self.state, self.message = ("waiting", "等待选定板卡的 USB") if self.serial else ("off", "")
            if values.get("released") is not None:
                values["released"].set()
        elif action == "save":
            if self.last_success is not None:
                self._save(*self.last_success, manual=True)
        elif action == "begin":
            self._begin(values)
        else:
            trace = self.batch.get(values.get("key"))
            if trace is None:
                return
            trace["metadata"].update({k: v for k, v in values.items() if k not in ("key", "stop_confirmed")})
            if "stop_confirmed" in values:
                trace["metadata"].setdefault("stop_confirmed", values["stop_confirmed"])
            if action == "finish":
                trace["until"] = values["finish_s"] + TAIL
                board = next((b for b in values["final_boards"]
                              if b["serial"] == trace["metadata"]["serial"] and b["batch"] == values["batch"]), {})
                trace["metadata"]["travelled_rad"] = board.get("travelled_rad")

    def _save(self, record_id, trace, *, manual=False):
        try:
            write_monitor_trace(self.history.directory, record_id, trace)
            if manual:
                meta = trace["metadata"]
                if not self.history.submit(dict(
                        id=record_id, timestamp=meta["timestamp"], kind="monitor", transport="TCP",
                        action=meta["action"], direction=meta["direction"], batch=meta.get("batch"),
                        reason="手动保存 USB 监测", stop_confirmed=meta.get("stop_confirmed"),
                        rods=[dict(slot=meta["slot"], serial=meta["serial"], role="participant",
                                   command=meta["command"], travelled_rad=meta.get("travelled_rad"))])):
                    raise RuntimeError(self.history.error)
            self.save_notice = ("监测数据已保存 · 可从故障记录导出" if trace["samples"]
                                else "已保存监测状态 · 无有效 USB 样本")
        except (OSError, RuntimeError, ValueError, TypeError) as exc:
            self.save_notice = f"监测数据保存失败 · {exc}"

    def _settle(self, now, *, closing=False):
        for key, trace in tuple(self.batch.items()):
            if not closing and trace["until"] > now:
                continue
            meta = trace["metadata"]
            fault_id = meta.get("fault_id")
            del self.batch[key]
            if not fault_id and (closing or not trace["samples"]):
                continue
            if closing:
                meta["closed_early"] = True
            rows = trace["samples"]
            meta["sample_count"] = len(rows)
            meta["capture_status"] = "unavailable"
            if rows:
                gaps = [b["started_s"] - a["started_s"] for a, b in zip(rows, rows[1:])]
                meta["max_sample_gap_s"] = max(gaps, default=None)
                meta["sample_gap_count"] = sum(gap > MAX_EXPECTED_GAP_S for gap in gaps)
                span = rows[-1]["started_s"] - rows[0]["started_s"]
                meta["actual_rate_hz"] = len(gaps) / span if span > 0 else None
                meta["first_sample_s"] = rows[0]["started_s"]
                meta["last_sample_s"] = rows[-1]["started_s"]
                meta["pre_roll_coverage_s"] = max(0.0, meta["begin_s"] - rows[0]["started_s"])
                meta["tail_coverage_s"] = max(0.0, rows[-1]["started_s"] - meta.get("finish_s", now))
                meta["capture_status"] = "partial" if (
                    trace["closed_usb"] or closing or meta.get("truncated") or meta["sample_gap_count"]
                    or min(meta["pre_roll_coverage_s"], meta["tail_coverage_s"]) < PRE_ROLL - MAX_EXPECTED_GAP_S
                ) else "complete"
            meta["elapsed_source"] = "host perf_counter; USB properties read sequentially"
            if fault_id:
                self._save(fault_id, trace)
            elif key == self.display_key and meta.get("result") in ("complete", "stopped"):
                self.last_success = key, trace

    def _drain_incoming(self):
        while True:
            try:
                generation, record = self.incoming.get_nowait()
            except Empty:
                return
            self._receive(generation, record)

    def _loop(self):
        try:
            while True:
                self.wake.clear()
                while True:
                    try:
                        action, values = self.commands.get_nowait()
                    except Empty:
                        break
                    if action == "close":
                        self._drain_incoming()
                        self._disconnect("上位机关闭")
                        self._settle(perf_counter(), closing=True)
                        return
                    self._command(action, values)
                self._drain_incoming()
                now = perf_counter()
                if self.serial and self.child is None and now >= self.retry_at:
                    self._launch(now)
                if self.child is not None and (self.child.poll() is not None
                        or now - self.last_rx > (1.5 if self.connected else 7.0)):
                    self._disconnect("USB 无采样应答，已保留已收到的数据")
                self._settle(now)
                self._publish()
                self.wake.wait(0.10)
        finally:
            self._disconnect("USB 监测结束")
