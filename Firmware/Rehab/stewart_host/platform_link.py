"""Synchronized, verified RH positions for the six platform actuators."""

from concurrent.futures import FIRST_EXCEPTION, ThreadPoolExecutor, wait
from contextlib import ExitStack
from dataclasses import dataclass
import json
import math
from pathlib import Path
import re
import secrets
import struct
import threading
import time

from rh_transport import Command, EthernetClient, CommandRejected, ProtocolError, board_address


STATUS, PREPARE, ENABLE, SETPOINT, STOP, RELEASE = (
    Command.PLATFORM_STATUS, Command.PLATFORM_PREPARE, Command.PLATFORM_ENABLE,
    Command.PLATFORM_SETPOINT, Command.PLATFORM_STOP, Command.PLATFORM_RELEASE,
)
STATUS_BODY = struct.Struct("<7I2f")
CALIBRATION_BODY = struct.Struct("<I7f")
SETPOINT_BODY = struct.Struct("<IIIff")
EPOCH = struct.Struct("<I")
PERIOD = 0.020
MAX_AGE = 0.100
LEAD_MS = 14
MAX_RTT = 0.010


@dataclass(frozen=True)
class Board:
    slot: int
    serial: str


def clock_ms(now):
    return int(now * 1000) & 0xFFFFFFFF


def read_boards(path):
    rows = json.loads(Path(path).read_text(encoding="utf-8-sig"))["boards"]
    if [row["slot"] for row in rows] != list(range(1, 7)):
        raise ValueError("板卡文件应依次登记通道 1–6")
    serials = [row["serial"].upper() for row in rows]
    registered = [serial for serial in serials if serial]
    if any(not re.fullmatch("[0-9A-F]{12}", serial) for serial in registered):
        raise ValueError("序列号应为 12 位十六进制字符串")
    if len(registered) != len(set(registered)):
        raise ValueError("板卡序列号重复")
    return [Board(slot, serial) for slot, serial in enumerate(serials, 1)]


CAL_FIELDS = (
    "reference_mm", "reference_turns", "mm_per_turn", "min_mm",
    "max_mm", "max_speed_mm_s", "max_accel_mm_s2",
)


def read_calibration(path, boards):
    try:
        data = json.loads(Path(path).read_text(encoding="utf-8-sig"))
        if data["commissioned"] is not True or data["stop_and_hold_verified"] is not True:
            return None
        error_mm = float(data["following_error_mm"])
        error_s = float(data["following_error_s"])
        if not all(math.isfinite(value) and value > 0 for value in (error_mm, error_s)):
            return None
        rows = data["actuators"]
        if [row["slot"] for row in rows] != list(range(1, 7)):
            return None
        result = []
        for row, board in zip(rows, boards):
            if row["serial"] != board.serial or row["verified"] is not True:
                return None
            values = tuple(float(row[key]) for key in CAL_FIELDS)
            struct.pack("<7f", *values)
            length, _, scale, low, high, speed, accel = values
            if not all(map(math.isfinite, values)) or not 0 < low < length < high or not scale:
                return None
            if speed <= 0 or accel <= 0 or not math.isfinite((high - low) / abs(scale)):
                return None
            result.append(values)
        return result, error_mm, error_s
    except (OSError, TypeError, ValueError, KeyError, OverflowError, struct.error):
        return None


class Channel:
    def __init__(self, board, address, client_factory):
        self.board = board
        self.client = client_factory(board, address)
        self.connected = False
        self.updated = 0.0
        self.retry_at = 0.0
        self.offset_ms = None
        self.rtt = math.inf
        self.sync_at = 0.0
        self.view = dict(slot=board.slot, serial=board.serial, connected=False, phase=0,
                         target_mm=None, length_mm=None, velocity_mm_s=None, gate_ready=False,
                         quiescent=False,
                         feedback_valid=False, homed=False, armed=False, frame=0, epoch=0,
                         fault="未连接" if board.serial else "待登记")

    def call(self, command, payload=b"", deadline=None):
        return self.client.request(command, payload=payload, deadline=deadline)

    def poll(self):
        if not self.board.serial or time.monotonic() < self.retry_at:
            return
        try:
            if not self.connected:
                self.client.connect()
                self.connected = True
            before = time.monotonic()
            status = self.client.platform_status(STATUS_BODY)
            after = time.monotonic()
            detail = getattr(self.client, "detail", "")
            if status is None:
                self.updated = after
                self.view.update(connected=True, transport_detail=detail, fault="需更新 USB 联动固件")
                return
            version, now, phase, epoch, frame, flags, faults, length, speed = status
            if version != 1 or phase > 4 or flags & ~31:
                raise ProtocolError("平台协议版本或状态无效")
            valid = bool(flags & 1)
            if valid and not all(map(math.isfinite, (length, speed))):
                raise ProtocolError("位置反馈无效")
            self.rtt = after - before
            if self.rtt <= MAX_RTT:
                self.offset_ms = (now - clock_ms((before + after) / 2)) & 0xFFFFFFFF
                self.sync_at = after
            self.updated = after
            self.view.update(connected=True, transport_detail=detail, length_mm=length if valid else None,
                             velocity_mm_s=speed if valid else None, phase=phase, frame=frame,
                             epoch=epoch, feedback_valid=valid, armed=bool(flags & 2),
                             gate_ready=bool(flags & 4), homed=bool(flags & 8),
                             quiescent=bool(flags & 16),
                             fault=f"0x{faults:08X}" if faults else "")
        except CommandRejected as exc:
            self.disconnect("固件不支持平台联动" if exc.result in (4, 6) else str(exc))
        except (OSError, ProtocolError) as exc:
            self.disconnect(str(exc))

    def disconnect(self, reason):
        self.client.close()
        self.connected = False
        self.offset_ms = None
        self.retry_at = time.monotonic() + 0.5
        self.view.update(connected=False, feedback_valid=False, gate_ready=False, quiescent=False,
                         target_mm=None, length_mm=None, velocity_mm_s=None, transport_detail="", fault=reason)

    def fresh(self, now):
        return (self.connected and self.offset_ms is not None
                and now - self.updated <= MAX_AGE and now - self.sync_at <= MAX_AGE)


class GroupLink:
    """Serialize commands per board and give six boards a common execution time."""

    period = PERIOD
    lead_ms = LEAD_MS
    setpoint_budget = None
    worker_name = "stewart-network"

    def __init__(self, boards_path, calibration_path, *, address_for=board_address,
                 client_factory=EthernetClient):
        self.boards = read_boards(boards_path)
        self.calibration = read_calibration(calibration_path, self.boards)
        self.channels = [Channel(board, address_for(board.slot), client_factory)
                         for board in self.boards]
        self.lock = threading.Lock()
        self.wake = threading.Event()
        self.cancel = threading.Event()
        self.shutdown = threading.Event()
        self.thread = None
        self.epoch = self.frame = 0
        self.phase = "offline"
        self.pending_enable = False
        self.target = None
        self._publish("尚未连接")

    def start(self):
        if self.thread is None:
            self.thread = threading.Thread(target=self._loop, name=self.worker_name, daemon=True)
            self.thread.start()

    def snapshot(self):
        with self.lock:
            return {**self.view, "boards": [dict(row) for row in self.view["boards"]]}

    def enable(self):
        with self.lock:
            if not self.view["ready"] or self.cancel.is_set() or self.shutdown.is_set():
                return False
            self.pending_enable = True
        self.wake.set()
        return True

    def set_lengths(self, lengths_mm, velocities_mm_s=None):
        positions = tuple(float(value) for value in lengths_mm)
        speeds = tuple(float(value) for value in (
            (0.0,) * 6 if velocities_mm_s is None else velocities_mm_s
        ))
        if len(positions) != 6 or len(speeds) != 6 or not all(map(math.isfinite, positions + speeds)):
            raise ValueError("位置和速度各需六个有限值")
        with self.lock:
            self.target = (time.monotonic(), positions, speeds)
        self.wake.set()

    def stop(self):
        with self.lock:
            self.cancel.set()
            self.pending_enable = False
            self.target = None
        self.wake.set()

    def close(self):
        self.shutdown.set()
        self.stop()

    def _ready(self):
        now = time.monotonic()
        return self.calibration is not None and all(
            channel.fresh(now) and channel.view["homed"] and channel.view["gate_ready"]
            and not channel.view["fault"] and channel.view["quiescent"] and channel.view["phase"] == 0
            for channel in self.channels
        )

    def _publish(self, reason=""):
        view = dict(state=self.phase, ready=self.phase == "idle" and self._ready(),
                    reason=reason, boards=[dict(channel.view) for channel in self.channels])
        with self.lock:
            self.view = view

    def _parallel(self, fn, arguments, deadline=None):
        futures = [self.workers[args[0]].submit(fn, *args) for args in arguments]
        if deadline is None or not futures:
            done, pending = futures, ()
        else:
            done, pending = wait(futures, timeout=max(0.0, deadline - time.monotonic()),
                                 return_when=FIRST_EXCEPTION)
        failures = []
        for future in done:
            try:
                future.result()
            except (OSError, ProtocolError, CommandRejected, ValueError) as exc:
                failures.append(exc)
        if pending:
            for future in pending:
                future.cancel()
            if not failures:
                failures.append(TimeoutError("六路目标应答超时"))
        return failures

    def _poll(self):
        self._parallel(Channel.poll, [(channel,) for channel in self.channels])

    def _group_call(self, command, payloads, deadline=None):
        return self._parallel(Channel.call, [
            (channel, command, payload, deadline) for channel, payload in zip(self.channels, payloads)
            if channel.connected
        ], deadline)

    def _arm(self):
        ready_until = time.monotonic() + MAX_AGE
        while not self._ready() and time.monotonic() < ready_until and not self.cancel.is_set():
            self._poll()
            time.sleep(0.005)
        if not self._ready() or self.cancel.is_set():
            return "六路尚未就绪"
        self.phase = "preparing"
        self._publish()
        self.epoch = secrets.randbelow(0xFFFFFFFF) + 1
        self.frame = 0
        self.awaiting_until = 0.0
        self.following_since = [None] * 6
        self.sent_goal = None
        failed = self._group_call(PREPARE, [CALIBRATION_BODY.pack(self.epoch, *row)
                                           for row in self.calibration[0]])
        if failed or self.cancel.is_set():
            return "准备失败或已取消"
        failed = self._group_call(ENABLE, [EPOCH.pack(self.epoch)] * 6)
        if failed or self.cancel.is_set():
            return "启用失败或已取消"
        deadline = time.monotonic() + 0.10
        while time.monotonic() < deadline and not self.cancel.is_set():
            self._poll()
            if all(channel.view["armed"] and channel.view["feedback_valid"]
                   and channel.view["phase"] == 2 and channel.view["epoch"] == self.epoch
                   and channel.fresh(time.monotonic()) for channel in self.channels):
                with self.lock:
                    self.target = (time.monotonic(), tuple(channel.view["length_mm"]
                                                           for channel in self.channels), (0.0,) * 6)
                self.phase = "running"
                self.next_send = 0.0
                return ""
        return "六路启用确认超时"

    def _send(self, now):
        with self.lock:
            target = self.target
        if target is None or now - target[0] > MAX_AGE:
            return "轨迹更新超时"
        rows, error_mm, error_s = self.calibration
        if self.frame:
            if any(channel.view["frame"] != self.frame for channel in self.channels):
                self.next_send = now + 0.003
                return "六路执行帧未确认" if now > self.awaiting_until else ""
            for index, (channel, goal) in enumerate(zip(self.channels, self.sent_goal)):
                if abs(channel.view["length_mm"] - goal) <= error_mm:
                    self.following_since[index] = None
                elif self.following_since[index] is None:
                    self.following_since[index] = now
                elif now - self.following_since[index] >= error_s:
                    return f"通道 {channel.board.slot} 杆长跟踪超差"
        _, positions, speeds = target
        self.frame = (self.frame + 1) & 0xFFFFFFFF or 1
        payloads = []
        for channel, cal, position, speed in zip(self.channels, rows, positions, speeds):
            if not cal[3] <= position <= cal[4] or abs(speed) > cal[5]:
                return f"通道 {channel.board.slot} 长度或速度超出行程配置"
            execution = (clock_ms(now) + self.lead_ms + channel.offset_ms) & 0xFFFFFFFF
            payloads.append(SETPOINT_BODY.pack(self.epoch, self.frame, execution, position, speed))
        if self.cancel.is_set():
            return "已停止请求"
        deadline = None if self.setpoint_budget is None else now + self.setpoint_budget
        failures = self._group_call(SETPOINT, payloads, deadline)
        if failures:
            return f"六路发送失败：{failures[0]}"
        self.sent_goal = positions
        self.next_send = now + self.period
        self.awaiting_until = now + self.lead_ms / 1000 + self.period
        for channel, position in zip(self.channels, positions):
            channel.view["target_mm"] = position
        return ""

    def _halt(self):
        if not self.epoch:
            return True
        measured_still = [self.phase != "running" and channel.view["epoch"] == 0
                          and channel.view["quiescent"] for channel in self.channels]
        self.phase = "stopping"
        self._publish("等待六路停止确认")
        payloads = [EPOCH.pack(self.epoch)] * 6
        self._group_call(STOP, payloads)
        deadline = time.monotonic() + 0.45
        stationary = [0] * 6
        while time.monotonic() < deadline:
            self._poll()
            for index, channel in enumerate(self.channels):
                view = channel.view
                if not channel.connected or not view["quiescent"] or view["armed"]:
                    stationary[index] = 0
                    continue
                if view["epoch"] == 0:
                    channel.view["target_mm"] = None
                    continue
                speed = view["velocity_mm_s"]
                stationary[index] = stationary[index] + 1 if speed is not None and abs(speed) <= 0.05 else 0
                if stationary[index] >= 2:
                    measured_still[index] = True
            self._parallel(Channel.call, [
                (channel, RELEASE, payload) for channel, payload, samples
                in zip(self.channels, payloads, stationary)
                if channel.connected and channel.view["epoch"] == self.epoch and samples >= 2
            ])
            if all(still and channel.connected and channel.view["quiescent"] and not channel.view["epoch"]
                   for channel, still in zip(self.channels, measured_still)):
                self.epoch = 0
                return True
            time.sleep(self.period)
        for channel, still in zip(self.channels, measured_still):
            if not channel.connected or channel.view["epoch"] or not still:
                channel.disconnect("本次停机未确认，请检查板卡")
        self.epoch = 0
        return False

    def _loop(self):
        reason = ""
        try:
            with ExitStack() as stack:
                # A tardy port may finish its transfer in the background. STOP
                # can run on its peers immediately without sharing that port.
                self.workers = {
                    channel: stack.enter_context(ThreadPoolExecutor(
                        max_workers=1, thread_name_prefix=f"stewart-board-{channel.board.slot}"))
                    for channel in self.channels
                }
                while True:
                    start = time.monotonic()
                    if self.cancel.is_set() or self.shutdown.is_set():
                        if self.epoch or self.phase != "fault":
                            confirmed = self._halt()
                            self.phase = "idle" if confirmed else "fault"
                            reason = "已停止" if confirmed else "停止未确认"
                        with self.lock:
                            self.cancel.clear()
                        if self.shutdown.is_set():
                            self._publish(reason)
                            break
                    self._poll()
                    with self.lock:
                        enable = self.pending_enable
                        self.pending_enable = False
                    if self.phase == "offline":
                        self.phase = "idle"
                    if enable and self.phase == "idle":
                        reason = self._arm()
                        if reason:
                            confirmed = self._halt()
                            self.phase = "idle" if confirmed else "fault"
                    if self.phase == "running":
                        now = time.monotonic()
                        if not all(channel.fresh(now) and channel.view["phase"] == 2
                                   and channel.view["epoch"] == self.epoch and channel.view["feedback_valid"]
                                   and channel.view["armed"] and not channel.view["fault"]
                                   for channel in self.channels):
                            reason = "通道失联、反馈过期或板卡故障"
                        elif now >= self.next_send:
                            reason = self._send(now)
                        if reason:
                            confirmed = self._halt()
                            self.phase = "fault"
                            if not confirmed:
                                reason += "，停止未确认"
                    if self.phase == "idle" and not reason and self.calibration is None:
                        reason = "缺少六杆实测标定和停机验收，当前仅查询"
                    self._publish(reason)
                    now = time.monotonic()
                    wait = max(0.0, self.period - (now - start))
                    if self.phase == "running":
                        wait = min(wait, max(0.0, self.next_send - now))
                    self.wake.wait(wait)
                    self.wake.clear()
        finally:
            for channel in self.channels:
                channel.client.close()
