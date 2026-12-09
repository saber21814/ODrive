"""Supervise a finite electrical-angle move on one or six V1.3 drives."""

from concurrent.futures import FIRST_EXCEPTION, ThreadPoolExecutor, wait
from contextlib import ExitStack
from datetime import datetime
from enum import IntEnum
import math
import re
import secrets
import struct
import threading
import time
from uuid import uuid4

from fault_history import rod_reason
from fault_readback import read_tcp_fault, read_usb_faults
from open_loop_contract import (IDLE, MAX_MOVE_MS, MAX_MOVE_RAD, MAX_MOVE_SPEED, QUIESCENT_PHASES,
                                SINGLE_BACKGROUND_MAX_AGE, SINGLE_PEER_POLL_PERIOD, SYNC_MAX_AGE,
                                OpenPhase, connection_signature, now_s, still_readback)
from platform_link import Board, clock_ms, read_boards
from rh_transport import Command, CommandRejected, EthernetClient, ProtocolError, RhSession, board_address
from usb_link import DIAGNOSTICS, SCAN_PERIOD, UsbClient, UsbDirectory, usb_drivers


class OpenCommand(IntEnum):
    STATUS = 39
    PREPARE = 40
    START_AT = 41
    HEARTBEAT = 42
    STOP = 43


STATUS = struct.Struct("<9I2f")
PREPARE = struct.Struct("<I5fI")
START_AT = struct.Struct("<II")
EPOCH = struct.Struct("<I")
COMPLETE = 1
HEARTBEAT_PERIOD = 0.050
# TCP on the CH394 measured up to 25 ms per request. Leave space for
# one heartbeat and one status query in the same 200 ms watchdog window.
TCP_HEARTBEAT_PERIOD = 0.080
START_LEAD = 0.150
START_RESERVE = 0.070
FIRST_HEARTBEAT_RESERVE = 0.035
MAX_RTT = 0.030
BACKGROUND_TIMEOUT = 0.080
IO_ERRORS = (OSError, ProtocolError, CommandRejected)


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
        self.connection_generation = 0
        self.view = self._unavailable("未连接" if board.serial else "待登记")
        self.last_status = None

    def _unavailable(self, fault):
        return dict(slot=self.board.slot, serial=self.board.serial, connected=False, transport_detail="",
                    port=self.client.endpoint if self.client.transport == "网口" else "",
                    eligible=False, armed=None, quiescent=False, axis_state=None, fault=fault, phase=0,
                    epoch=0, tick=None, platform_fault=None, started_tick=None,
                    target_rad=None, travelled_rad=None, outcome=0,
                    read_at_s=None, connection_generation=self.connection_generation)

    def poll(self, reconnect, deadline):
        if not self.board.serial or (reconnect and now_s() < self.retry_at):
            return
        try:
            if not self.client.connected:
                if not reconnect:
                    raise ConnectionError(f"{self.client.transport}已断开")
                self.client.connect()
                self.connection_generation += 1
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
                row.update(phase=phase, epoch=epoch, tick=tick, platform_fault=faults,
                           started_tick=started, axis_state=state, outcome=outcome,
                           armed=bool(flags & 1), eligible=bool(flags & 2), quiescent=bool(flags & 4),
                           target_rad=target, travelled_rad=travelled)
            row.update(connected=True, transport_detail=self.client.detail, port=self.client.endpoint,
                       read_at_s=after, connection_generation=self.connection_generation)
            self.updated, self.view = after, row
            self.last_status = row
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
        return self.updated > after and still_readback(self.view)

    def can_start(self, now):
        return (self.is_still(now - SYNC_MAX_AGE) and self.view["eligible"] and not self.view["fault"]
                and self.offset_ms is not None and now - self.synced <= SYNC_MAX_AGE)


class GroupFault(RuntimeError):
    def __init__(self, stage, problems=(), *, operator=False):
        self.stage, self.problems, self.operator = stage, problems, operator
        details = [f"{'通道 ' + str(slot) if slot else '未登记单杆'} · {detail}" for slot, detail in problems]
        super().__init__(" · ".join((stage, *details)))


class OpenLoopLink:
    def __init__(self, boards_path, *, drivers=usb_drivers, ethernet=False, address_for=board_address,
                 fault_history=None, firmware_repo=None, usb_monitor=None):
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
        self.guard_single_surroundings = False
        self.job_connections = None
        self.job_epoch = None
        self.single_result = None
        self.wanted_single = ""
        self.single = None
        self.other_polls = {}
        self.state = "offline"
        self.stop_confirmed = True
        self.unknown_stop = None
        self.deferred_fault = None
        self.fault_history, self.firmware_repo = fault_history, firmware_repo
        self.usb_monitor = usb_monitor if ethernet else None
        self.monitor_key = None
        self.job_context = {}
        self.diagnosing = False
        self.home_boundary = None
        self.home_moves = []
        self.home_interrupted = None
        self.home_faulted = False
        self.home_notice = "在平台处于实际起点时，点击「设为起点」"
        self.returning = False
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
            if any(len(row) != 5 or abs(row[0]) > MAX_MOVE_RAD or abs(row[1]) > MAX_MOVE_SPEED for row in rows):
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
                            and 0 < abs(velocity) <= MAX_MOVE_SPEED and abs(angle) <= MAX_MOVE_RAD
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

    def run_single(self, serial, row, duration_ms, *, check_surroundings=False, guard=None):
        rows = self._validate((row,), 1, duration_ms, "单杆")
        serial = serial.upper()
        if not serial:
            return None
        return self._queue(rows, duration_ms, serial, check_surroundings=check_surroundings, guard=guard)

    def run(self, rows, duration_ms, *, action="", direction="", guard=None):
        rows = self._validate(rows, 6, duration_ms, "六路")
        return self._queue(rows, duration_ms, "", action=action, direction=direction, guard=guard) is not None

    @staticmethod
    def _motion_boundary(boards):
        if any(not row["connected"] or row["tick"] is None
               or row["axis_state"] != IDLE or row["armed"] is not False or not row["quiescent"]
               or row["phase"] not in QUIESCENT_PHASES for row in boards):
            return None
        return tuple((row["connection_generation"], row["epoch"], row["tick"]) for row in boards)

    def _forget_home(self, message):
        if self.home_boundary is not None:
            self.home_boundary = None
            self.home_moves.clear()
            self.home_interrupted = None
            self.home_faulted = False
            self.home_notice = message

    def _refresh_home(self, boards):
        if self.home_boundary is None:
            return
        current = self._motion_boundary(boards)
        if current is None or any(
                old[:2] != new[:2] or ((new[2] - old[2]) & 0xFFFFFFFF) >= 0x80000000
                for old, new in zip(self.home_boundary, current)):
            self._forget_home("板卡连接、故障或运动批次已变化，请核对实际位置后重新设为起点")
        else:
            self.home_boundary = current

    def mark_home(self, *, guard=None):
        with self.lock:
            if not self.view["ready"] or self.cancel.is_set() or self.shutdown.is_set():
                return False
            if guard is not None and not guard.matches(self.view):
                return False
            boundary = self._motion_boundary(self.view["boards"])
            if boundary is None:
                return False
            self.home_boundary = boundary
            self.home_moves.clear()
            self.home_faulted = False
            self.home_notice = "已设本次会话起点"
            self.view.update(home_marked=True, home_steps=0, home_notice=self.home_notice, home_faulted=False)
        self.wake.set()
        return True

    def return_home(self, *, guard=None):
        return self._queue(None, None, "", action="返回起点", returning=True, guard=guard) is not None

    @staticmethod
    def _unsafe_neighbours(boards, serial, now, max_age):
        return [(row["slot"], row["fault"] or "未确认待机且 PWM 关闭")
                for row in boards if row["serial"] and row["serial"] != serial
                and (row["fault"] or not still_readback(row)
                     or (row["phase"] == OpenPhase.FAULT and row["eligible"] is not True)
                     or row["read_at_s"] is None or now - row["read_at_s"] > max_age)]

    def _queue(self, rows, duration_ms, serial, *, action="", direction="", returning=False,
               check_surroundings=False, guard=None):
        with self.lock:
            ready = (self.view["single_ready"] and self.wanted_single == serial) if serial else self.view["ready"]
            if not ready or self.view["busy"] or self.cancel.is_set() or self.shutdown.is_set():
                return None
            if guard is not None and not guard.matches(self.view):
                return None
            if returning and (self.home_boundary is None or not self.home_moves):
                return None
            if check_surroundings and self._unsafe_neighbours(
                    self.view["boards"], serial, now_s(), SYNC_MAX_AGE):
                return None
            if serial:
                self._forget_home("已请求单杆移动，请核对实际位置后重新设为起点")
            self.returning = returning
            self.job_id = (self.job_id or 0) + 1
            self.run_serial = serial
            self.guard_single_surroundings = check_surroundings
            self.job_connections = guard.connections if guard is not None else None
            self.job_active = True
            self.pending = rows, duration_ms
            self.job_context = {"action": action or ("单杆调试" if serial else "六路联动"),
                                "direction": direction or (("正向" if rows[0][0] > 0 else "反向") if serial else ""),
                                "started_at": datetime.now().astimezone().isoformat(timespec="milliseconds")}
            self.single_result = None
            self.clear_notice = ""
            self.view.update(single_clear_ready=False, clear_notice="", ready=False, single_ready=False, busy=True, run_serial=serial, job_id=self.job_id,
                             single_result=None, state="preparing", reason="等待启动确认", returning=returning,
                             home_marked=self.home_boundary is not None, home_steps=len(self.home_moves),
                             home_notice=self.home_notice, home_faulted=self.home_faulted)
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
            busy = self.job_active or self.clearing or self.diagnosing or not self.stop_confirmed
            available = (not busy and self.state != "offline"
                         and not self.cancel.is_set() and not self.shutdown.is_set())
            boards = [channel.view.copy() for channel in self.channels]
            if not self.job_active and self.home_interrupted is None:
                self._refresh_home(boards)
            home_notice = self.home_notice
            if self.home_boundary is not None and self.home_interrupted is None and any(row["fault"] for row in boards):
                self.home_faulted = True
                home_notice = "起点已保留，待清故障"
            selected = self.single if self.single and self.single.board.serial == self.wanted_single else None
            state = "preparing" if self.pending is not None else self.state
            if self.pending is not None:
                reason = "等待启动确认"
            self.view = dict(state=state, ready=available and self._ready(self.channels),
                             reason=reason, stop_confirmed=self.stop_confirmed, busy=busy, diagnosing=self.diagnosing,
                             single=selected.view.copy() if selected else None,
                             single_ready=bool(available and selected and self._ready((selected,))),
                             single_clear_ready=bool(available and selected and selected.is_still(now_s() - SYNC_MAX_AGE)),
                             clearing=self.clearing, clear_notice=self.clear_notice,
                             run_serial=self.run_serial, job_id=self.job_id, single_result=self.single_result,
                             boards=boards, returning=self.returning,
                             home_marked=self.home_boundary is not None, home_steps=len(self.home_moves),
                             home_notice=home_notice, home_faulted=self.home_faulted)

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
            problems.extend((futures[future].board.slot, f"{futures[future].client.transport}应答超时")
                            for future in pending)
        return sorted(problems)

    def _broadcast(self, command, values, deadline, *, early=True):
        return self._parallel(OpenChannel.call, [(ch, (command, payload)) for ch, payload in values], deadline,
                              early=early)

    def _poll(self, channels, reconnect, deadline=None, *, early=True):
        return self._parallel(OpenChannel.poll, [(ch, (reconnect,)) for ch in channels], deadline, early=early)

    @staticmethod
    def _require(problems, stage):
        if problems:
            raise GroupFault(stage, problems)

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

    def _new_fault_event(self, fault, rows, duration_ms, channels):
        problems = dict(fault.problems)
        command_fields = ("target_rad", "velocity_rad_s", "acceleration_rad_s2", "current_a", "ramp_s")
        rods = []
        for channel, command in zip(channels, rows):
            slot = channel.board.slot
            row = channel.view.copy()
            same_run = row["epoch"] == self.job_epoch or self.job_epoch is None
            details = {"before_stop": row}
            if not row["connected"] and channel.last_status is not None:
                details["last_connected_status"] = channel.last_status.copy()
            rods.append(dict(slot=slot, serial=channel.board.serial,
                             role="first_reported" if slot in problems else "participant",
                             reason=problems.get(slot, ""),
                             command=dict(zip(command_fields, command)),
                             travelled_rad=row["travelled_rad"] if same_run else None,
                             faults={"platform": row["platform_fault"]} if same_run else {},
                             details=details))
        # A guarded single move may be cancelled by a read-only neighbour.
        # Keep its evidence separate from the commanded rod's stop readback.
        for channel in self.channels:
            slot = channel.board.slot
            if channel not in channels and slot in problems:
                row = channel.view.copy()
                details = {"before_stop": row}
                if not row["connected"] and channel.last_status is not None:
                    details["last_connected_status"] = channel.last_status.copy()
                rods.append(dict(slot=slot, serial=channel.board.serial, role="first_reported",
                                 reason=problems[slot], command={}, travelled_rad=None,
                                 faults={"platform": row["platform_fault"]}, details=details))
        return dict(id=uuid4().hex, timestamp=datetime.now().astimezone().isoformat(timespec="milliseconds"),
                    kind="single" if self.run_serial else "group", transport="TCP" if self.ethernet else "USB",
                    batch=self.job_epoch, duration_ms=duration_ms, reason=str(fault), stage=fault.stage,
                    stop_confirmed=False, rods=rods, **self.job_context)

    def _record_fault(self, event, channels, *, confirmed):
        event["stop_confirmed"] = confirmed
        after = now_s()
        candidates = {}
        for channel, rod in zip(channels, event["rods"]):
            row = channel.view.copy()
            still = channel.is_still(after - SYNC_MAX_AGE)
            same_batch = event["batch"] is None or row["epoch"] == event["batch"]
            rod["details"]["after_stop"] = row
            rod["stop_confirmed"] = still
            if still and same_batch:
                rod["travelled_rad"] = row["travelled_rad"]
                before_bits = rod["faults"].get("platform") or 0
                rod["faults"]["platform"] = before_bits | (row["platform_fault"] or 0)
            if rod["role"] != "first_reported":
                if not still:
                    rod["role"] = "stop_unconfirmed"
                elif same_batch and event["batch"] is not None and row["outcome"] == 2:
                    rod["role"] = "group_stopped"
                else:
                    rod["role"] = "participant"
            if rod["role"] == "first_reported" or (same_batch and row["outcome"] in (3, 4, 5, 6)):
                if confirmed and still and same_batch and row["tick"] is not None:
                    candidates[channel] = (rod, row["tick"], channel.updated)
                else:
                    rod["details"]["readback_error"] = "未确认同一批次的板卡已停稳或连接已中断"
        # Persist the observed fault even if the diagnostic RPC or board is lost.
        self.fault_history.submit(event)
        if not confirmed and event["batch"] is not None:
            self.deferred_fault = event, channels
        if not candidates or self.shutdown.is_set():
            return
        self.diagnosing = True
        self._publish("正在回读已停机板卡的故障详情")
        try:
            self._read_fault_details(candidates)
            self.fault_history.submit(event)
        finally:
            self.diagnosing = False

    def _read_fault_details(self, candidates):
        if self.ethernet:
            deadline = now_s() + BACKGROUND_TIMEOUT
            futures = {channel: self.workers[channel].submit(read_tcp_fault, channel.client, deadline)
                       for channel in candidates}
            done, _ = wait(futures.values(), timeout=max(0.0, deadline - now_s()))
            responses = {}
            for channel, future in futures.items():
                try:
                    if future not in done:
                        future.cancel()
                        raise TimeoutError("网口故障详情读回超时")
                    responses[channel.board.serial] = future.result()
                except (OSError, RuntimeError, ValueError) as error:
                    responses[channel.board.serial] = {"error": str(error)}
        else:
            try:
                responses = read_usb_faults(tuple(ch.board.serial for ch in candidates), self.firmware_repo)
            except (OSError, RuntimeError, ValueError) as error:
                responses = {ch.board.serial: {"error": str(error)} for ch in candidates}
        for channel, (rod, tick, observed_at) in candidates.items():
            response = responses.get(channel.board.serial) or {"error": "板卡未返回详细诊断"}
            if "error" in response:
                rod["details"]["readback_error"] = response["error"]
                continue
            if not self.ethernet:
                uptime = response["details"].get("uptime_ms")
                elapsed = int((now_s() - observed_at + SYNC_MAX_AGE) * 1000)
                if uptime is None or ((uptime - tick) & 0xFFFFFFFF) > elapsed:
                    rod["details"]["readback_error"] = "USB 回读无法关联到同一次板卡上电"
                    continue
            rod["details"].pop("readback_error", None)
            rod["details"]["readback"] = response
            codes = {k: v for k, v in response["faults"].items() if v is not None}
            codes["platform"] = codes.get("platform", 0) | (rod["faults"].get("platform") or 0)
            rod["faults"].update(codes)

    @staticmethod
    def _fault_summary(event, reason):
        labels = [f"{'杆 ' + str(rod['slot']) if rod['slot'] else rod['serial']} · {rod_reason(rod)}"
                  for rod in event["rods"] if rod["role"] == "first_reported"]
        return " · ".join((reason, *labels))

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

    def _monitor_event(self, event_type, **fields):
        if self.monitor_key is not None:
            self.usb_monitor.notify(event_type, key=self.monitor_key, **fields)

    def _run_job(self, rows, duration_ms, channels, label):
        if self.usb_monitor is None or self.run_serial:
            return self._execute_job(rows, duration_ms, channels, label)
        self.monitor_key = uuid4().hex
        self._monitor_event("begin", begin_s=now_s(), job_id=self.job_id,
                            timestamp=datetime.now().astimezone().isoformat(timespec="milliseconds"),
                            transport="TCP", action=self.job_context["action"], direction=self.job_context["direction"],
                            duration_ms=duration_ms,
                            boards=tuple(dict(slot=ch.board.slot, serial=ch.board.serial, command=dict(zip(
                                ("target_rad", "velocity_rad_s", "acceleration_rad_s2", "current_a", "ramp_s"), row)))
                                         for ch, row in zip(channels, rows)))
        try:
            return self._execute_job(rows, duration_ms, channels, label)
        finally:
            self._monitor_event("finish", finish_s=now_s(), result=self.state, batch=self.job_epoch,
                                stop_confirmed=self.stop_confirmed,
                                final_boards=tuple(dict(slot=ch.board.slot, serial=ch.board.serial,
                                    batch=ch.view["epoch"], travelled_rad=ch.view["travelled_rad"],
                                    started_tick=ch.view["started_tick"], axis_state=ch.view["axis_state"],
                                    armed=ch.view["armed"]) for ch in channels))
            self.monitor_key = None

    def _monitor_fault(self, event):
        if event is not None:
            self._monitor_event("fault", fault_id=event["id"], first_report_s=now_s(),
                                first_reported_slots=tuple(rod["slot"] for rod in event["rods"]
                                                           if rod["role"] == "first_reported"))

    def _input_connections_match(self):
        return (self.job_connections is None
                or self.job_connections == connection_signature(ch.view for ch in self.channels))

    def _execute_job(self, rows, duration_ms, channels, label):
        self.job_epoch = None
        self.job_may_move = False
        self._poll(self.channels if self.guard_single_surroundings else channels, True)
        if not self._input_connections_match():
            self.state = "stopped"
            return "板卡连接已变化，启动已取消"
        if not self.run_serial:
            with self.lock:
                self._refresh_home([ch.view for ch in channels])
                if self.returning and self.home_boundary is None:
                    self.state = "stopped"
                    return "取消返回起点 · " + self.home_notice
        if self.cancel.is_set():
            self.state = "stopped"
            return "启动已取消"
        surroundings = self._unsafe_neighbours(
            (ch.view for ch in self.channels), self.run_serial, now_s(), SYNC_MAX_AGE
        ) if self.guard_single_surroundings else []
        if not self._ready(channels) or surroundings:
            self.state = "fault"
            reason = "其他已登记杆状态异常" if surroundings else f"{label}板卡状态或时钟校准已变化"
            if self.fault_history is not None:
                problems = [(ch.board.slot, ch.view["fault"] or "板卡未就绪")
                            for ch in channels if not ch.can_start(now_s())]
                event = self._new_fault_event(GroupFault(reason, problems + surroundings), rows, duration_ms, channels)
                self._monitor_fault(event)
                confirmed = all(ch.is_still(now_s() - SYNC_MAX_AGE) for ch in channels)
                self._monitor_event("stop", stop_readback_s=now_s(), stop_confirmed=confirmed)
                self._record_fault(event, channels, confirmed=confirmed)
                return self._fault_summary(event, reason)
            return str(GroupFault(reason, surroundings))
        epoch = self.job_epoch = secrets.randbelow(0xFFFFFFFF) + 1
        group = [(ch, EPOCH.pack(epoch)) for ch in channels]
        self.state = "preparing"
        self._publish(f"等待{label}准备确认")
        try:
            prep = [(ch, PREPARE.pack(epoch, *row, duration_ms)) for ch, row in zip(channels, rows)]
            self._require(self._broadcast(OpenCommand.PREPARE, prep, now_s() + 0.075), "准备失败")
            if self.cancel.is_set():
                raise GroupFault("启动已取消", operator=True)
            due = now_s() + START_LEAD
            schedule = [(ch, START_AT.pack(epoch, (clock_ms(due) + ch.offset_ms) & 0xFFFFFFFF))
                        for ch in channels]
            self._require(self._broadcast(OpenCommand.START_AT, schedule, due - START_RESERVE), "定时启动失败")
            self._monitor_event("scheduled", planned_start_s=due, batch=epoch)
            self.state = "scheduled"
            self._publish(f"{label}已确认启动计划")
            self._monitor(epoch, group, due, duration_ms)
        except GroupFault as exc:
            why = str(exc)
            event = (self._new_fault_event(exc, rows, duration_ms, channels)
                     if self.fault_history is not None else None)
            if not exc.operator:
                self._monitor_fault(event)
            self.state = "stopping"
            self._publish(f"{why} · 正在确认{label}停止")
            self.stop_confirmed = self._confirm_stop(epoch, channels)
            self._monitor_event("stop", stop_readback_s=now_s(), stop_confirmed=self.stop_confirmed)
            self.state = "stopped" if self.cancel.is_set() and self.stop_confirmed else "fault"
            if event is not None and (not exc.operator or not self.stop_confirmed):
                if exc.operator:
                    self._monitor_fault(event)
                self._record_fault(event, channels, confirmed=self.stop_confirmed)
                why = self._fault_summary(event, why)
            return f"{why} · {'已停止' if self.stop_confirmed else '停止未确认'}"
        self.state = "complete"
        return f"{label}电角指令已完成"

    @classmethod
    def _rescale_home_move(cls, rows, distances):
        peak = max(map(abs, distances))
        if not peak:
            return None
        active = [(distance, abs(distance) / peak, row) for distance, row in zip(distances, rows) if distance]
        speed = min(abs(row[1]) / weight for _, weight, row in active)
        accel = min(row[2] / weight for _, weight, row in active)
        targets = []
        seconds = 0.0
        for distance, row in zip(distances, rows):
            if not distance:
                targets.append((0.0,) * 5)
                continue
            weight = abs(distance) / peak
            velocity = math.copysign(min(abs(row[1]), speed * weight), distance)
            acceleration = min(row[2], accel * weight)
            target = PREPARE.unpack(PREPARE.pack(1, distance, velocity, acceleration, *row[3:], 1))[1:-1]
            d, v, a = abs(target[0]), abs(target[1]), target[2]
            if not d or not v or not a:
                raise ValueError("回退量超出板端数值精度")
            ramp_distance = v * v / (2 * a)
            motion = math.sqrt(2 * d / a) if d <= ramp_distance else v / a + (d - ramp_distance) / v
            seconds = max(seconds, motion, target[4])
            targets.append(target)
        if seconds + 0.3 > MAX_MOVE_MS / 1000:
            raise ValueError("回退预计超出板端运行时限")
        duration = min(MAX_MOVE_MS, math.ceil((seconds + 1) * 1000))
        return cls._validate(targets, len(rows), duration, "返回起点"), duration

    def _settle_home_interruption(self, rows, undo, epoch, may_move):
        boards = [channel.view for channel in self.channels]
        actual = self._motion_boundary(boards)
        if actual is None or any(
                old[0] != new[0] or ((new[2] - old[2]) & 0xFFFFFFFF) >= 0x80000000
                or (new[1] != epoch if may_move else new[1] not in (old[1], epoch))
                for old, new in zip(self.home_boundary, actual)):
            self._forget_home("无法核对同一连接和运动批次的停机数据，请确认实际位置后重设起点")
            return
        progress = []
        for board, (target, *_) in zip(boards, rows):
            travelled = board["travelled_rad"] if may_move else 0.0
            completed = may_move and board["phase"] == OpenPhase.COMPLETE
            if (travelled is None or not math.isfinite(travelled)
                    or (travelled and (not target or (travelled > 0) != (target > 0)))
                    or (may_move and (board["phase"] == OpenPhase.IDLE or board["target_rad"] != target))
                    or (completed and (board["outcome"] != COMPLETE or abs(travelled) < abs(target)))):
                self._forget_home("板端累计电角无法核对，请确认实际位置后重设起点")
                return
            progress.append(math.copysign(min(abs(travelled), abs(target)), target))
        # During return, the transmitted target is the negative of the saved offset.
        distances = [delta - row[0] if undo else delta for row, delta in zip(rows, progress)]
        try:
            remaining = self._rescale_home_move(rows, distances)
        except (ValueError, OverflowError, struct.error, ZeroDivisionError) as error:
            self._forget_home(f"无法生成回退动作 · {error} · 请确认实际位置后重设起点")
            return
        if undo:
            self.home_moves.pop()
        if remaining is not None:
            self.home_moves.append(remaining)
        self.home_boundary = actual
        self.home_notice = "停机数据已核对，可按剩余电角指令返回" if self.home_moves else "起点已保留，没有待回退的动作"

    def _finish_home_move(self, rows, duration_ms, *, undo=False):
        with self.lock:
            if self.home_boundary is None:
                return
            if self.state != "complete":
                self.home_faulted |= self.state == "fault"
                interruption = (rows, undo, self.job_epoch, self.job_may_move)
                if self.stop_confirmed:
                    self._settle_home_interruption(*interruption)
                else:
                    self.home_interrupted = interruption
                    self.home_notice = "等待六路停机读回，暂不能返回起点"
                return
            if undo:
                self.home_moves.pop()
            else:
                self.home_moves.append((rows, duration_ms))
            self.home_boundary = self._motion_boundary([ch.view for ch in self.channels])
            self.home_notice = "可按电角指令原路返回"

    def _run_home(self):
        while self.home_moves:
            rows, duration_ms = self.home_moves[-1]
            reverse = tuple((-angle, -velocity, acceleration, current, ramp)
                            for angle, velocity, acceleration, current, ramp in rows)
            reason = self._run_job(reverse, duration_ms, self.channels, "返回起点")
            self._finish_home_move(reverse, duration_ms, undo=True)
            if self.state != "complete":
                return reason
        with self.lock:
            self.home_faulted = False
            self.home_notice = "已完成本次会话的反向电角指令，请核对实际位置"
            return self.home_notice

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
            self.job_may_move = True
            self._require(self._broadcast(OpenCommand.HEARTBEAT, recipients, beat_deadline), "组心跳失败")
            first_heartbeat = False
            self._require(self._poll(channels, False, deadline), "状态回读失败")
            active, problems = [], []
            for channel, payload in group:
                row = channel.view
                if row["epoch"] != epoch or row["fault"]:
                    problems.append((channel.board.slot, row["fault"] or "运行批次不符"))
                elif row["phase"] in (OpenPhase.SCHEDULED, OpenPhase.ACTIVE):
                    active.append((channel, payload))
                elif (row["phase"] != OpenPhase.COMPLETE or row["outcome"] != COMPLETE
                      or not channel.is_still(now)):
                    problems.append((channel.board.slot, "板端提前结束或停机未确认"))
            self._require(problems, "运行故障")
            if self.guard_single_surroundings:
                self._require(self._unsafe_neighbours(
                    (ch.view for ch in self.channels), self.run_serial, now_s(), SINGLE_BACKGROUND_MAX_AGE),
                    "其他已登记杆状态异常")
            if not self._input_connections_match():
                raise GroupFault("板卡连接已变化")
            if not active:
                return
            recipients = active
            if len(channels) == 1 and now >= next_read_only:
                self._watch_other_channels(channels[0], now)
                next_read_only = now + SINGLE_PEER_POLL_PERIOD
            if now_s() >= due:
                self.state = "running"
            self._publish("运行中" if self.state == "running" else "等待计划启动")
            next_beat = deadline
            self.cancel.wait(max(0.0, next_beat - now_s()))
        raise GroupFault("操作员请求停止", operator=True)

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
                        if self.returning:
                            reason = self._run_home()
                        else:
                            channels = (self.single,) if run_serial else self.channels
                            reason = self._run_job(*pending, channels, "单杆" if run_serial else "六路")
                            if not run_serial:
                                self._finish_home_move(*pending)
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
                                with self.lock:
                                    if self.home_interrupted is not None:
                                        interruption, self.home_interrupted = self.home_interrupted, None
                                        self._settle_home_interruption(*interruption)
                                reason = "此前停机未确认 · 已读回参与板卡待机和 PWM 关闭"
                                if self.deferred_fault is not None:
                                    event, failed_channels = self.deferred_fault
                                    self.deferred_fault = None
                                    self._record_fault(event, failed_channels, confirmed=True)
                                    reason = self._fault_summary(event, reason)
                    self._publish(reason, finish_job=pending is not None, clear_done=clear_done)
                    self.wake.wait(0.100)
        finally:
            for channel in {*self.channels, self.single} - {None}:
                channel.client.close()
