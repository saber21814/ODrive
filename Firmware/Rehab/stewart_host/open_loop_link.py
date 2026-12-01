"""Supervise a finite electrical-angle move across six V1.3 USB drives."""

from concurrent.futures import FIRST_EXCEPTION, ThreadPoolExecutor, wait
from contextlib import ExitStack
from enum import IntEnum
import math
import secrets
import struct
import threading
import time

from platform_link import clock_ms, read_boards
from rh_transport import Command, CommandRejected, ProtocolError, RhSession
from usb_link import DIAGNOSTICS, SCAN_PERIOD, UsbClient, UsbDirectory, usb_drivers


# Python 3.12 on Windows reports monotonic() on a 15.625 ms tick.
now_s = time.perf_counter


class OpenCommand(IntEnum):
    STATUS = 39
    PREPARE = 40
    START_AT = 41
    HEARTBEAT = 42
    STOP = 43


class OpenPhase(IntEnum):
    IDLE = 0
    PREPARED = 1
    SCHEDULED = 2
    ACTIVE = 3
    COMPLETE = 4
    STOPPED = 5
    FAULT = 6


STATUS = struct.Struct("<9I2f")
PREPARE = struct.Struct("<I5fI")
START_AT = struct.Struct("<II")
EPOCH = struct.Struct("<I")
IDLE = 1
COMPLETE = 1
HEARTBEAT_PERIOD = 0.050
START_LEAD = 0.150
START_RESERVE = 0.070
FIRST_HEARTBEAT_RESERVE = 0.035
MAX_RTT = 0.030
SYNC_MAX_AGE = 0.250
MAX_MOVE_MS = 1_350_000
IO_ERRORS = (OSError, ProtocolError, CommandRejected)
QUIESCENT_PHASES = (OpenPhase.IDLE, OpenPhase.COMPLETE, OpenPhase.STOPPED, OpenPhase.FAULT)


class OpenLoopClient(UsbClient):
    clock = staticmethod(now_s)

    def __init__(self, board, directory):
        super().__init__(board, directory)
        self.supports_open_loop = None
        self.needs_flush = False

    def close(self):
        super().close()
        self.supports_open_loop = None
        self.needs_flush = False

    def request(self, command, response=None, payload=b"", *, deadline=None):
        status_query = command == OpenCommand.STATUS and not payload
        motion_request = self.supports_open_loop and OpenCommand.PREPARE <= command <= OpenCommand.STOP
        if not status_query and not motion_request:
            return super().request(command, response, payload, deadline=deadline)
        if deadline is not None and now_s() >= deadline:
            raise TimeoutError("USB 发送时限已过")
        try:
            if self.needs_flush:
                self.stream.reset_input_buffer()
                self.needs_flush = False
            return RhSession.request(self, command, response, payload, deadline=deadline)
        except (OSError, ProtocolError):
            self.needs_flush = True
            raise

    def open_status(self, deadline):
        if self.supports_open_loop is not False:
            try:
                result = self.request(OpenCommand.STATUS, STATUS, deadline=deadline)
            except CommandRejected as exc:
                if self.supports_open_loop or exc.result not in (4, 6):
                    raise
                self.supports_open_loop = False
            else:
                self.supports_open_loop = True
                return result, None
        if now_s() >= self.next_diagnostics:
            words = self.request(Command.DIAGNOSTICS, DIAGNOSTICS, deadline=deadline)
            armed, faults = bool(words[29]), words[2]
            self.legacy_diagnostics = (armed, faults)
            self.next_diagnostics = now_s() + SCAN_PERIOD
        return None, self.legacy_diagnostics


class OpenChannel:
    def __init__(self, board, directory):
        self.board = board
        self.client = OpenLoopClient(board, directory)
        self.updated = self.synced = self.retry_at = 0.0
        self.offset_ms = None
        self.view = self._unavailable("未连接" if board.serial else "待登记")

    def _unavailable(self, fault):
        return dict(slot=self.board.slot, serial=self.board.serial, connected=False, transport_detail="",
                    eligible=False, armed=None, quiescent=False, axis_state=None, fault=fault, phase=0,
                    epoch=0, started_tick=None, target_rad=None, travelled_rad=None, outcome=0)

    def poll(self, reconnect, deadline):
        if not self.board.serial or (reconnect and now_s() < self.retry_at):
            return
        try:
            if self.client.stream is None:
                if not reconnect:
                    raise ConnectionError("USB 已断开")
                self.client.connect()
            before = now_s()
            status, legacy = self.client.open_status(deadline)
            after = now_s()
            if status is None:
                armed, faults = legacy
                fault = "需更新 USB 开环固件"
                if faults:
                    fault += f" · 0x{faults:08X}"
                row = self._unavailable(fault)
                row.update(armed=armed)
            else:
                version, tick, epoch, phase, started, state, flags, faults, outcome, target, travelled = status
                if (version != 1 or phase > OpenPhase.FAULT or flags & ~7 or outcome > 6
                        or not math.isfinite(target) or not math.isfinite(travelled)):
                    raise ProtocolError("开环状态报文无效")
                if after - before <= MAX_RTT:
                    self.offset_ms = (tick - clock_ms((before + after) / 2)) & 0xFFFFFFFF
                    self.synced = after
                row = self._unavailable(f"0x{faults:08X}" if faults else "")
                row.update(phase=phase, epoch=epoch, started_tick=started, axis_state=state, outcome=outcome,
                           armed=bool(flags & 1), eligible=bool(flags & 2), quiescent=bool(flags & 4),
                           target_rad=target, travelled_rad=travelled)
            row.update(connected=True, transport_detail=self.client.detail)
            self.updated, self.view = after, row
        except IO_ERRORS as exc:
            self.offset_ms = None
            self.view = self._unavailable(str(exc))
            if not reconnect:
                raise
            self.retry_at = now_s() + SCAN_PERIOD
            self.client.close()

    def call(self, command, payload, deadline):
        if self.client.stream is None:
            raise ConnectionError("USB 已断开")
        self.client.request(command, payload=payload, deadline=deadline)

    def is_still(self, after):
        row = self.view
        return (self.updated > after and row["connected"] and row["phase"] in QUIESCENT_PHASES
                and row["axis_state"] == IDLE and row["quiescent"] and row["armed"] is False)

    def can_start(self, now):
        return (self.is_still(now - SYNC_MAX_AGE) and self.view["eligible"] and not self.view["fault"]
                and self.offset_ms is not None and now - self.synced <= SYNC_MAX_AGE)


class GroupFault(RuntimeError):
    pass


class OpenLoopLink:
    def __init__(self, boards_path, *, drivers=usb_drivers):
        self.boards = read_boards(boards_path)
        self.directory = UsbDirectory(drivers)
        self.channels = [OpenChannel(board, self.directory) for board in self.boards]
        self.registered = {board.serial for board in self.boards if board.serial}
        self.thread = None
        self.lock = threading.Lock()
        self.wake = threading.Event()
        self.cancel = threading.Event()
        self.shutdown = threading.Event()
        self.pending = None
        self.state = "offline"
        self.stop_confirmed = True
        self.unknown_stop_since = None
        self._publish("尚未连接")

    def start(self):
        if self.thread is None:
            self.directory.thread.start()
            self.thread = threading.Thread(target=self._loop, name="stewart-usb-open", daemon=True)
            self.thread.start()

    def close(self):
        self.shutdown.set()
        self.directory.shutdown.set()
        self.stop()

    def stop(self):
        with self.lock:
            self.pending = None
            self.cancel.set()
        self.wake.set()

    def run(self, rows, duration_ms):
        try:
            rows = tuple(tuple(map(float, row)) for row in rows)
            if len(rows) != 6 or not isinstance(duration_ms, int) or not 0 < duration_ms <= MAX_MOVE_MS:
                raise ValueError
            if all(not row[0] for row in rows):
                raise ValueError
            for row in rows:
                angle, velocity, acceleration, current, ramp = row
                if not all(map(math.isfinite, row)):
                    raise ValueError
                if angle:
                    if not (math.copysign(1, angle) == math.copysign(1, velocity)
                            and 0 < abs(velocity) <= 450 and abs(angle) <= 6000
                            and acceleration > 0 and current > 0 and ramp > 0):
                        raise ValueError
                elif any(row):
                    raise ValueError
                PREPARE.pack(1, *row, duration_ms)
        except (ValueError, TypeError, OverflowError, IndexError, struct.error):
            raise ValueError("六路开环参数无效") from None
        with self.lock:
            if not self.view["ready"] or self.pending is not None or self.cancel.is_set() or self.shutdown.is_set():
                return False
            self.pending = rows, duration_ms
            self.view["ready"] = False
        self.wake.set()
        return True

    def snapshot(self):
        with self.lock:
            snapshot = {**self.view, "boards": [dict(row) for row in self.view["boards"]]}
        serials, error = self.directory.snapshot()
        snapshot["unregistered"] = tuple(sorted(serials - self.registered))
        if error and snapshot["state"] in ("offline", "idle"):
            snapshot["reason"] = error
        return snapshot

    def _ready(self):
        now = now_s()
        return self.stop_confirmed and all(channel.can_start(now) for channel in self.channels)

    def _publish(self, reason=""):
        with self.lock:
            ready = (self.state in ("idle", "complete", "stopped", "fault") and self._ready()
                     and self.pending is None and not self.cancel.is_set())
            self.view = dict(state=self.state, ready=ready, reason=reason, stop_confirmed=self.stop_confirmed,
                             boards=[channel.view.copy() for channel in self.channels])

    def _parallel(self, call, arguments, deadline, *, early=True):
        futures = {self.workers[ch].submit(call, ch, *args, deadline): ch for ch, args in arguments}
        if not futures:
            return []
        options = {"return_when": FIRST_EXCEPTION} if early else {}
        done, pending = wait(futures, timeout=None if deadline is None else max(0.0, deadline - now_s()),
                             **options)
        problems = []
        for future in done:
            try:
                future.result()
            except IO_ERRORS as exc:
                problems.append((futures[future].board.slot, str(exc)))
        for future in pending:
            future.cancel()
        if pending and not problems:
            problems.append((min(futures[future].board.slot for future in pending), "USB 应答超时"))
        return sorted(problems)

    def _broadcast(self, command, values, deadline, *, early=True):
        return self._parallel(OpenChannel.call, [(ch, (command, payload)) for ch, payload in values], deadline,
                              early=early)

    def _poll(self, reconnect, deadline=None, *, early=True):
        return self._parallel(OpenChannel.poll, [(ch, (reconnect,)) for ch in self.channels], deadline, early=early)

    @staticmethod
    def _require(problems, stage):
        if problems:
            slot, detail = problems[0]
            raise GroupFault(f"{stage} · 通道 {slot} · {detail}")

    def _confirm_stop(self, epoch):
        since = now_s()
        self._broadcast(OpenCommand.STOP, [(ch, EPOCH.pack(epoch)) for ch in self.channels],
                        since + 0.080, early=False)
        until = since + 0.450
        while now_s() < until:
            self._poll(False, min(until, now_s() + 0.055), early=False)
            if all(channel.is_still(since) for channel in self.channels):
                return True
            time.sleep(0.015)
        self.unknown_stop_since = since
        return False

    def _run_group(self, rows, duration_ms):
        self._poll(True)
        if self.cancel.is_set():
            self.state = "stopped"
            return "启动已取消"
        if not self._ready():
            self.state = "fault"
            return "六路板卡状态或时钟校准已变化"
        epoch = secrets.randbelow(0xFFFFFFFF) + 1
        group = [(ch, EPOCH.pack(epoch)) for ch in self.channels]
        self.state = "preparing"
        self._publish("等待六路准备确认")
        why = ""
        try:
            prep = [(ch, PREPARE.pack(epoch, *row, duration_ms)) for ch, row in zip(self.channels, rows)]
            self._require(self._broadcast(OpenCommand.PREPARE, prep, now_s() + 0.075), "准备失败")
            if self.cancel.is_set():
                raise GroupFault("启动已取消")
            due = now_s() + START_LEAD
            schedule = [(ch, START_AT.pack(epoch, (clock_ms(due) + ch.offset_ms) & 0xFFFFFFFF))
                        for ch in self.channels]
            self._require(self._broadcast(OpenCommand.START_AT, schedule, due - START_RESERVE), "定时启动失败")
            self.state = "scheduled"
            self._publish("六路已确认启动计划")
            self._monitor(epoch, group, due, duration_ms)
        except GroupFault as exc:
            why = str(exc)
        if not why:
            self.state = "complete"
            return "本组电角指令已完成"
        self.state = "stopping"
        self._publish(f"{why} · 正在确认六路停止")
        self.stop_confirmed = self._confirm_stop(epoch)
        self.state = "stopped" if self.cancel.is_set() and self.stop_confirmed else "fault"
        return f"{why} · {'已停止' if self.stop_confirmed else '停止未确认'}"

    def _monitor(self, epoch, group, due, duration_ms):
        next_beat = now_s()
        until = due + duration_ms / 1000.0 + SYNC_MAX_AGE
        recipients = group
        first_heartbeat = True
        while not self.cancel.is_set():
            now = now_s()
            if now >= until:
                raise GroupFault("本组运行超时")
            deadline = next_beat + HEARTBEAT_PERIOD
            beat_deadline = min(deadline, due - FIRST_HEARTBEAT_RESERVE) if first_heartbeat else deadline
            if first_heartbeat and now >= beat_deadline:
                raise GroupFault("已超过首个组心跳发送窗口")
            self._require(self._broadcast(OpenCommand.HEARTBEAT, recipients, beat_deadline), "组心跳失败")
            first_heartbeat = False
            self._require(self._poll(False, deadline), "状态回读失败")
            active = []
            for channel, payload in group:
                row = channel.view
                if row["epoch"] != epoch or row["fault"]:
                    raise GroupFault(f"通道 {channel.board.slot} · {row['fault'] or '运行批次不符'}")
                if row["phase"] in (OpenPhase.SCHEDULED, OpenPhase.ACTIVE):
                    active.append((channel, payload))
                elif (row["phase"] != OpenPhase.COMPLETE or row["outcome"] != COMPLETE
                      or not channel.is_still(now)):
                    raise GroupFault(f"通道 {channel.board.slot} · 板端提前结束或停机未确认")
            if not active:
                return
            recipients = active
            if now_s() >= due:
                self.state = "running"
            self._publish("运行中" if self.state == "running" else "等待计划启动")
            next_beat = deadline
            self.cancel.wait(max(0.0, next_beat - now_s()))
        raise GroupFault("操作员请求停止")

    def _loop(self):
        reason = "等待六路板卡"
        try:
            with ExitStack() as stack:
                self.workers = {ch: stack.enter_context(ThreadPoolExecutor(
                    max_workers=1, thread_name_prefix=f"stewart-open-{ch.board.slot}")) for ch in self.channels}
                while not self.shutdown.is_set():
                    self.wake.clear()
                    with self.lock:
                        pending, self.pending = self.pending, None
                        if self.cancel.is_set():
                            pending = None
                            self.cancel.clear()
                    if pending is not None:
                        reason = self._run_group(*pending)
                    else:
                        self._poll(True)
                        if self.state == "offline":
                            self.state, reason = "idle", ""
                        if self.unknown_stop_since is not None and all(
                                ch.is_still(self.unknown_stop_since) for ch in self.channels):
                            self.stop_confirmed = True
                            self.unknown_stop_since = None
                            reason = "此前停机未确认 · 已读回六路待机和 PWM 关闭"
                    self._publish(reason)
                    self.wake.wait(0.100)
        finally:
            for channel in self.channels:
                channel.client.close()
