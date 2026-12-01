"""Supervise a finite electrical-angle move on one or six V1.3 drives."""

from concurrent.futures import FIRST_EXCEPTION, ThreadPoolExecutor, wait
from contextlib import ExitStack
from enum import IntEnum
import math
import re
import secrets
import struct
import threading
import time

from platform_link import Board, clock_ms, read_boards
from rh_transport import Command, CommandRejected, EthernetClient, ProtocolError, RhSession, board_address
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
# TCP on the CH394 measured up to 25 ms per request. Leave space for
# one heartbeat and one status query in the same 200 ms watchdog window.
TCP_HEARTBEAT_PERIOD = 0.080
START_LEAD = 0.150
START_RESERVE = 0.070
FIRST_HEARTBEAT_RESERVE = 0.035
MAX_RTT = 0.030
SYNC_MAX_AGE = 0.250
MAX_MOVE_MS = 1_350_000
BACKGROUND_TIMEOUT = 0.080
IO_ERRORS = (OSError, ProtocolError, CommandRejected)
QUIESCENT_PHASES = (OpenPhase.IDLE, OpenPhase.COMPLETE, OpenPhase.STOPPED, OpenPhase.FAULT)


class OpenStatusClient:
    clock = staticmethod(now_s)

    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.supports_open_loop = None
        self.next_diagnostics = 0.0

    def close(self):
        # Clear the negotiated open-loop capability across connection changes.
        self.supports_open_loop = None
        self.next_diagnostics = 0.0
        super().close()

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
            self.legacy_diagnostics = bool(words[29]), words[2]
            self.next_diagnostics = now_s() + SCAN_PERIOD
        return None, self.legacy_diagnostics


class OpenLoopClient(OpenStatusClient, UsbClient):
    def __init__(self, board, directory):
        super().__init__(board, directory)
        self.needs_flush = False

    @property
    def connected(self):
        return self.stream is not None

    @property
    def endpoint(self):
        return self.stream.port if self.connected else ""

    def close(self):
        self.needs_flush = False
        super().close()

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


class EthernetOpenLoopClient(OpenStatusClient, EthernetClient):
    @property
    def connected(self):
        return self.sock is not None

    @property
    def endpoint(self):
        return f"{self.address[0]}:{self.address[1]}"

    @property
    def detail(self):
        return f"网口 · {self.endpoint}"

    def request(self, command, response=None, payload=b"", *, deadline=None):
        if not self.connected:
            raise ConnectionError("网口已断开")
        try:
            return super().request(command, response, payload, deadline=deadline)
        except (OSError, ProtocolError):
            # A partial or unverified TCP frame cannot be resumed safely.
            # Closing also lets the board retire this transport's motion lease.
            self.close()
            raise


class OpenChannel:
    def __init__(self, board, client):
        self.board = board
        self.client = client
        self.updated = self.synced = self.retry_at = 0.0
        self.offset_ms = None
        self.view = self._unavailable("未连接" if board.serial else "待登记")

    def _unavailable(self, fault):
        return dict(slot=self.board.slot, serial=self.board.serial, connected=False, transport_detail="",
                    port=self.client.endpoint if self.client.transport == "网口" else "",
                    eligible=False, armed=None, quiescent=False, axis_state=None, fault=fault, phase=0,
                    epoch=0, started_tick=None, target_rad=None, travelled_rad=None, outcome=0)

    def poll(self, reconnect, deadline):
        if not self.board.serial or (reconnect and now_s() < self.retry_at):
            return
        try:
            if not self.client.connected:
                if not reconnect:
                    raise ConnectionError(f"{self.client.transport}已断开")
                self.client.connect()
            before = now_s()
            status, legacy = self.client.open_status(deadline)
            after = now_s()
            if status is None:
                armed, faults = legacy
                fault = f"需更新支持{self.client.transport}开环的固件"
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
            row.update(connected=True, transport_detail=self.client.detail, port=self.client.endpoint)
            self.updated, self.view = after, row
        except IO_ERRORS as exc:
            self.offset_ms = None
            self.view = self._unavailable(str(exc))
            if not reconnect:
                raise
            self.retry_at = now_s() + SCAN_PERIOD
            self.client.close()

    def call(self, command, payload, deadline):
        if not self.client.connected:
            raise ConnectionError(f"{self.client.transport}已断开")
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
    def __init__(self, boards_path, *, drivers=usb_drivers, ethernet=False, address_for=board_address):
        self.boards = read_boards(boards_path)
        self.ethernet = ethernet
        self.directory = None if ethernet else UsbDirectory(drivers)
        self.channels = [
            OpenChannel(board, EthernetOpenLoopClient(board, address_for(board.slot))
                        if ethernet else OpenLoopClient(board, self.directory))
            for board in self.boards
        ]
        self.registered = {board.serial for board in self.boards if board.serial}
        self.thread = None
        self.lock = threading.Lock()
        self.wake = threading.Event()
        self.cancel = threading.Event()
        self.shutdown = threading.Event()
        self.pending = None
        self.pending_clear = None
        self.clearing = False
        self.clear_notice = ""
        self.job_active = False
        self.job_id = None
        self.run_serial = ""
        self.job_epoch = None
        self.single_result = None
        self.wanted_single = ""
        self.single = None
        self.other_polls = {}
        self.state = "offline"
        self.stop_confirmed = True
        self.unknown_stop = None
        self._publish("尚未连接")

    def start(self):
        if self.thread is None:
            if self.directory is not None:
                self.directory.thread.start()
            self.thread = threading.Thread(target=self._loop, name="stewart-open", daemon=True)
            self.thread.start()

    def close(self):
        self.shutdown.set()
        if self.directory is not None:
            self.directory.shutdown.set()
        self.stop()

    def stop(self):
        with self.lock:
            self.cancel.set()
        self.wake.set()

    @staticmethod
    def _validate(rows, count, duration_ms, label):
        try:
            rows = tuple(tuple(map(float, row)) for row in rows)
            if len(rows) != count or type(duration_ms) is not int or not 0 < duration_ms <= MAX_MOVE_MS:
                raise ValueError
            if any(len(row) != 5 or abs(row[0]) > 6000 or abs(row[1]) > 450 for row in rows):
                raise ValueError
            # Validate the actual float32 values consumed by the board.
            rows = tuple(PREPARE.unpack(PREPARE.pack(1, *row, duration_ms))[1:-1] for row in rows)
            if all(not row[0] for row in rows):
                raise ValueError
            for angle, velocity, acceleration, current, ramp in rows:
                if not all(map(math.isfinite, (angle, velocity, acceleration, current, ramp))):
                    raise ValueError
                if angle:
                    if not (math.copysign(1, angle) == math.copysign(1, velocity)
                            and 0 < abs(velocity) <= 450 and abs(angle) <= 6000
                            and acceleration > 0 and current > 0 and ramp > 0):
                        raise ValueError
                elif any((velocity, acceleration, current, ramp)):
                    raise ValueError
        except (ValueError, TypeError, OverflowError, struct.error):
            raise ValueError(f"{label}开环参数无效") from None
        return rows

    def select_single(self, serial):
        serial = serial.upper()
        if serial and not re.fullmatch("[0-9A-F]{12}", serial):
            raise ValueError("序列号应为 12 位十六进制字符串")
        if self.ethernet and serial and serial not in self.registered:
            return False
        with self.lock:
            if serial == self.wanted_single:
                return True
            if self.view["busy"] or self.shutdown.is_set():
                return False
            self.wanted_single = serial
            self.clear_notice = ""
            self.view.update(single=None, single_ready=False, single_clear_ready=False, clear_notice="")
        self.wake.set()
        return True

    def clear_single(self, serial, action=None):
        if not self.ethernet and action is None:
            return False
        serial = serial.upper()
        with self.lock:
            if (not self.view["single_clear_ready"] or self.wanted_single != serial
                    or self.view["busy"] or self.cancel.is_set() or self.shutdown.is_set()):
                return False
            self.pending_clear = serial, action
            self.clearing = True
            self.clear_notice = "正在清故障并读回板端状态"
            self.view.update(busy=True, ready=False, single_ready=False, single_clear_ready=False,
                             clearing=True, clear_notice=self.clear_notice)
        self.wake.set()
        return True

    def run_single(self, serial, row, duration_ms):
        rows = self._validate((row,), 1, duration_ms, "单杆")
        serial = serial.upper()
        if not serial:
            return None
        return self._queue(rows, duration_ms, serial)

    def run(self, rows, duration_ms):
        rows = self._validate(rows, 6, duration_ms, "六路")
        return self._queue(rows, duration_ms, "") is not None

    def _queue(self, rows, duration_ms, serial):
        with self.lock:
            ready = (self.view["single_ready"] and self.wanted_single == serial) if serial else self.view["ready"]
            if not ready or self.view["busy"] or self.cancel.is_set() or self.shutdown.is_set():
                return None
            self.job_id = (self.job_id or 0) + 1
            self.run_serial = serial
            self.job_active = True
            self.pending = rows, duration_ms
            self.single_result = None
            self.clear_notice = ""
            self.view.update(single_clear_ready=False, clear_notice="", ready=False, single_ready=False, busy=True, run_serial=serial, job_id=self.job_id,
                             single_result=None, state="preparing", reason="等待启动确认")
            job_id = self.job_id
        self.wake.set()
        return job_id

    def snapshot(self):
        with self.lock:
            snapshot = {**self.view, "boards": [dict(row) for row in self.view["boards"]]}
            for key in ("single", "single_result"):
                if snapshot[key] is not None:
                    snapshot[key] = dict(snapshot[key])
        snapshot["transport"] = "网口" if self.ethernet else "USB"
        if self.directory is not None:
            serials, error = self.directory.snapshot()
            snapshot["unregistered"] = tuple(sorted(serials - self.registered))
            if error and snapshot["state"] in ("offline", "idle"):
                snapshot["reason"] = error
        else:
            snapshot["unregistered"] = ()
        return snapshot

    @staticmethod
    def _ready(channels):
        now = now_s()
        return all(channel.can_start(now) for channel in channels)

    def _publish(self, reason="", *, finish_job=False, clear_done=None):
        with self.lock:
            if finish_job:
                if self.run_serial:
                    row = self.single.view.copy()
                    if row["epoch"] != self.job_epoch:
                        for key in ("target_rad", "travelled_rad", "started_tick"):
                            row[key] = None
                    self.single_result = dict(row, result=self.state, reason=reason)
                self.job_active = False
            if clear_done is not None:
                self.clearing = False
                self.clear_notice = clear_done
            busy = self.job_active or self.clearing or not self.stop_confirmed
            available = (not busy and self.state != "offline"
                         and not self.cancel.is_set() and not self.shutdown.is_set())
            selected = self.single if self.single and self.single.board.serial == self.wanted_single else None
            state = "preparing" if self.pending is not None else self.state
            if self.pending is not None:
                reason = "等待启动确认"
            self.view = dict(state=state, ready=available and self._ready(self.channels),
                             reason=reason, stop_confirmed=self.stop_confirmed, busy=busy,
                             single=selected.view.copy() if selected else None,
                             single_ready=bool(available and selected and self._ready((selected,))),
                             single_clear_ready=bool(available and selected and selected.is_still(now_s() - SYNC_MAX_AGE)),
                             clearing=self.clearing, clear_notice=self.clear_notice,
                             run_serial=self.run_serial, job_id=self.job_id, single_result=self.single_result,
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
            channel = min((futures[future] for future in pending), key=lambda item: item.board.slot)
            problems.append((channel.board.slot, f"{channel.client.transport}应答超时"))
        return sorted(problems)

    def _broadcast(self, command, values, deadline, *, early=True):
        return self._parallel(OpenChannel.call, [(ch, (command, payload)) for ch, payload in values], deadline,
                              early=early)

    def _poll(self, channels, reconnect, deadline=None, *, early=True):
        return self._parallel(OpenChannel.poll, [(ch, (reconnect,)) for ch in channels], deadline, early=early)

    @staticmethod
    def _require(problems, stage):
        if problems:
            slot, detail = problems[0]
            target = f"通道 {slot}" if slot else "未登记单杆"
            raise GroupFault(f"{stage} · {target} · {detail}")

    def _confirm_stop(self, epoch, channels):
        since = now_s()
        self._broadcast(OpenCommand.STOP, [(ch, EPOCH.pack(epoch)) for ch in channels],
                        since + 0.080, early=False)
        until = since + 0.450
        while now_s() < until:
            self._poll(channels, False, min(until, now_s() + 0.055), early=False)
            if all(channel.is_still(since) for channel in channels):
                return True
            time.sleep(0.015)
        self.unknown_stop = (since, channels)
        return False

    def _run_clear(self, serial, action):
        channel = self.single
        since = now_s()
        self._poll((channel,), True)
        if self.shutdown.is_set() or self.cancel.is_set():
            return "清故障已取消"
        if channel.board.serial != serial or not channel.is_still(since):
            return "清故障未执行 · 未确认所选板卡处于待机且 PWM 关闭"
        detail = ""
        try:
            if self.ethernet:
                deadline = now_s() + BACKGROUND_TIMEOUT
                self.workers[channel].submit(channel.call, Command.BENCH_CLEAR_FAULTS, b"", deadline).result()
                detail = "清故障已回执"
            else:
                detail = action(serial)
        except (OSError, RuntimeError, ValueError) as error:
            detail = f"清故障未确认 · {error}"
        since = now_s()
        self._poll((channel,), True)
        if not channel.is_still(since):
            return f"{detail} · 未读回待机状态"
        if channel.view["fault"]:
            return f"{detail} · 板端故障 {channel.view['fault']}"
        return detail or "已读回，板端无故障"

    def _run_job(self, rows, duration_ms, channels, label):
        self.job_epoch = None
        self._poll(channels, True)
        if self.cancel.is_set():
            self.state = "stopped"
            return "启动已取消"
        if not self._ready(channels):
            self.state = "fault"
            return f"{label}板卡状态或时钟校准已变化"
        epoch = self.job_epoch = secrets.randbelow(0xFFFFFFFF) + 1
        group = [(ch, EPOCH.pack(epoch)) for ch in channels]
        self.state = "preparing"
        self._publish(f"等待{label}准备确认")
        try:
            prep = [(ch, PREPARE.pack(epoch, *row, duration_ms)) for ch, row in zip(channels, rows)]
            self._require(self._broadcast(OpenCommand.PREPARE, prep, now_s() + 0.075), "准备失败")
            if self.cancel.is_set():
                raise GroupFault("启动已取消")
            due = now_s() + START_LEAD
            schedule = [(ch, START_AT.pack(epoch, (clock_ms(due) + ch.offset_ms) & 0xFFFFFFFF))
                        for ch in channels]
            self._require(self._broadcast(OpenCommand.START_AT, schedule, due - START_RESERVE), "定时启动失败")
            self.state = "scheduled"
            self._publish(f"{label}已确认启动计划")
            self._monitor(epoch, group, due, duration_ms)
        except GroupFault as exc:
            why = str(exc)
            self.state = "stopping"
            self._publish(f"{why} · 正在确认{label}停止")
            self.stop_confirmed = self._confirm_stop(epoch, channels)
            self.state = "stopped" if self.cancel.is_set() and self.stop_confirmed else "fault"
            return f"{why} · {'已停止' if self.stop_confirmed else '停止未确认'}"
        self.state = "complete"
        return f"{label}电角指令已完成"

    def _watch_other_channels(self, channel, now):
        for other in self.channels:
            if other is channel:
                continue
            previous = self.other_polls.get(other)
            if previous is not None and not previous.done():
                continue
            self.other_polls[other] = self.workers[other].submit(
                other.poll, True, now + BACKGROUND_TIMEOUT)

    def _monitor(self, epoch, group, due, duration_ms):
        next_beat = now_s()
        until = due + duration_ms / 1000.0 + SYNC_MAX_AGE
        recipients = group
        channels = tuple(ch for ch, _ in group)
        next_read_only = 0.0
        first_heartbeat = True
        period = TCP_HEARTBEAT_PERIOD if self.ethernet else HEARTBEAT_PERIOD
        while not self.cancel.is_set():
            now = now_s()
            if now >= until:
                raise GroupFault("运行超时")
            deadline = next_beat + period
            beat_deadline = min(deadline, due - FIRST_HEARTBEAT_RESERVE) if first_heartbeat else deadline
            if first_heartbeat and now >= beat_deadline:
                raise GroupFault("已超过首个组心跳发送窗口")
            self._require(self._broadcast(OpenCommand.HEARTBEAT, recipients, beat_deadline), "组心跳失败")
            first_heartbeat = False
            self._require(self._poll(channels, False, deadline), "状态回读失败")
            active = []
            for channel, payload in group:
                row = channel.view
                if row["epoch"] != epoch or row["fault"]:
                    self._require([(channel.board.slot, row["fault"] or "运行批次不符")], "运行故障")
                if row["phase"] in (OpenPhase.SCHEDULED, OpenPhase.ACTIVE):
                    active.append((channel, payload))
                elif (row["phase"] != OpenPhase.COMPLETE or row["outcome"] != COMPLETE
                      or not channel.is_still(now)):
                    self._require([(channel.board.slot, "板端提前结束或停机未确认")], "运行故障")
            if not active:
                return
            recipients = active
            if len(channels) == 1 and now >= next_read_only:
                self._watch_other_channels(channels[0], now)
                next_read_only = now + SCAN_PERIOD
            if now_s() >= due:
                self.state = "running"
            self._publish("运行中" if self.state == "running" else "等待计划启动")
            next_beat = deadline
            self.cancel.wait(max(0.0, next_beat - now_s()))
        raise GroupFault("操作员请求停止")

    def _update_single(self, serial, executor):
        if self.single is not None:
            if self.single.board.serial == serial:
                return
            if not self.single.board.slot:
                # A timed-out poll can still be completing on this executor.
                executor.submit(self.single.client.close).result()
                del self.workers[self.single]
            self.single = None
        if serial:
            self.single = next((ch for ch in self.channels if ch.board.serial == serial), None)
            if self.single is None:
                board = Board(0, serial)
                self.single = OpenChannel(board, OpenLoopClient(board, self.directory))
                self.workers[self.single] = executor

    def _loop(self):
        reason = "等待板卡"
        try:
            with ExitStack() as stack:
                self.workers = {ch: stack.enter_context(ThreadPoolExecutor(
                    max_workers=1, thread_name_prefix=f"stewart-open-{ch.board.slot}")) for ch in self.channels}
                single_worker = stack.enter_context(ThreadPoolExecutor(
                    max_workers=1, thread_name_prefix="stewart-open-unregistered"))
                while not self.shutdown.is_set():
                    self.wake.clear()
                    with self.lock:
                        pending, self.pending = self.pending, None
                        pending_clear, self.pending_clear = self.pending_clear, None
                        serial, run_serial = self.wanted_single, self.run_serial
                        if pending is None and pending_clear is None:
                            self.cancel.clear()
                    self._update_single(serial, single_worker)
                    clear_done = None
                    if pending is not None:
                        channels = (self.single,) if run_serial else self.channels
                        reason = self._run_job(*pending, channels, "单杆" if run_serial else "六路")
                    elif pending_clear is not None:
                        wait(self.other_polls.values())
                        self.other_polls.clear()
                        clear_done = self._run_clear(*pending_clear)
                    else:
                        wait(self.other_polls.values())
                        self.other_polls.clear()
                        channels = self.channels
                        if self.single is not None and not self.single.board.slot:
                            channels = (*channels, self.single)
                        self._poll(channels, True)
                        if self.state == "offline":
                            self.state, reason = "idle", ""
                        if self.unknown_stop is not None:
                            since, participants = self.unknown_stop
                            if all(ch.is_still(since) for ch in participants):
                                self.stop_confirmed = True
                                self.unknown_stop = None
                                reason = "此前停机未确认 · 已读回参与板卡待机和 PWM 关闭"
                    self._publish(reason, finish_job=pending is not None, clear_done=clear_done)
                    self.wake.wait(0.100)
        finally:
            for channel in {*self.channels, self.single} - {None}:
                channel.client.close()
