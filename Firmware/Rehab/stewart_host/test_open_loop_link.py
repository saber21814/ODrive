import json
from pathlib import Path
import tempfile
import time
from types import SimpleNamespace
import unittest
import zlib

from open_loop_link import EPOCH, PREPARE, START_AT, STATUS, OpenCommand, OpenLoopLink, OpenPhase
from platform_link import clock_ms
from rh_transport import Command, HEADER, HELLO_REPLY, IDENTITY, WORD
from usb_link import DIAGNOSTICS, ODRIVE_USB_ID


DEFAULT_ROWS = [(25, 20, 10, 1, 1), (-12.5, -10, 5, 1, 1), (0, 0, 0, 0, 0),
                (25, 20, 10, 1, 1), (25, 20, 10, 1, 1), (25, 20, 10, 1, 1)]


class BoardModel:
    def __init__(self, slot, events):
        self.slot = slot
        self.clock_offset = (0xFFFF0000 + slot * 31 - clock_ms(time.perf_counter())) & 0xFFFFFFFF
        self.events = events
        self.epoch = self.due = self.started = 0
        self.target = self.travelled = 0.0
        self.phase = OpenPhase.IDLE
        self.last_heartbeat = None
        self.outcome = 0
        self.unplugged = False
        self.old_firmware = False
        self.motion_time = 0.080 + slot * 0.010
        self.no_ack = None
        self.entered = []

    def _refresh(self, now):
        if self.phase == OpenPhase.SCHEDULED and (now - self.due) & 0xFFFFFFFF < 0x80000000:
            if self.last_heartbeat is None or time.perf_counter() - self.last_heartbeat >= 0.200:
                self.phase, self.outcome = OpenPhase.FAULT, 4
                return
            self.started = self.due
            self.phase = OpenPhase.ACTIVE if self.target else OpenPhase.COMPLETE
            if self.target:
                self.entered.append((self.due - self.clock_offset) & 0xFFFFFFFF)
            else:
                self.outcome = 1
        elapsed_ms = (now - self.started) & 0xFFFFFFFF
        if self.phase == OpenPhase.ACTIVE and elapsed_ms / 1000 >= self.motion_time:
            self.phase, self.outcome, self.travelled = OpenPhase.COMPLETE, 1, self.target

    def handle(self, command, payload):
        self.events.append((time.perf_counter(), self.slot, "write", command))
        if self.unplugged:
            return None
        now = (clock_ms(time.perf_counter()) + self.clock_offset) & 0xFFFFFFFF
        self._refresh(now)
        result, body = 0, b""
        if command == Command.HELLO:
            body = HELLO_REPLY.pack(1, 256, 0x1201)
        elif command == Command.GET_IDENTITY:
            body = IDENTITY.pack(0, self.slot)
        elif command == Command.DIAGNOSTICS:
            body = DIAGNOSTICS.pack(*([0] * 63))
        elif self.old_firmware:
            return WORD.pack(6)
        elif command == OpenCommand.STATUS:
            armed = self.phase == OpenPhase.ACTIVE
            ready = self.phase in (OpenPhase.IDLE, OpenPhase.COMPLETE, OpenPhase.STOPPED)
            flags = int(armed) | (6 if ready else 0)
            body = STATUS.pack(1, now, self.epoch, self.phase, self.started, 9 if armed else 1,
                               flags, 0, self.outcome, self.target, self.travelled)
        elif command == OpenCommand.PREPARE:
            self.epoch, self.target, *params = PREPARE.unpack(payload)
            self.phase, self.outcome, self.started, self.travelled = OpenPhase.PREPARED, 0, 0, 0.0
        elif command == OpenCommand.START_AT:
            epoch, self.due = START_AT.unpack(payload)
            if epoch != self.epoch or self.phase != OpenPhase.PREPARED:
                result = 4
            else:
                self.phase = OpenPhase.SCHEDULED
                self.last_heartbeat = None
        elif command in (OpenCommand.HEARTBEAT, OpenCommand.STOP):
            epoch, = EPOCH.unpack(payload)
            if epoch != self.epoch:
                result = 4
            elif command == OpenCommand.HEARTBEAT:
                self.last_heartbeat = time.perf_counter()
            elif self.phase in (OpenPhase.PREPARED, OpenPhase.SCHEDULED, OpenPhase.ACTIVE):
                self.phase, self.outcome = OpenPhase.STOPPED, 2
        else:
            raise AssertionError(f"Unexpected command {command}")
        return None if command == self.no_ack else WORD.pack(result) + body


class SerialPort:
    def __init__(self, board, port, timeout):
        self.board, self.port, self.timeout = board, port, timeout
        self.pending = bytearray()
        self.closed = False

    def reset_input_buffer(self):
        self.pending.clear()

    def write(self, packet):
        _, _, _, size, self.command, session, sequence = HEADER.unpack_from(packet)
        payload = self.board.handle(self.command, packet[HEADER.size:HEADER.size + size])
        if payload is not None:
            if self.command == Command.HELLO:
                session = 1024 + self.board.slot
            frame = HEADER.pack(b"RH", 1, 1, len(payload), self.command, session, sequence) + payload
            self.pending.extend(frame + WORD.pack(zlib.crc32(frame)))
        return len(packet)

    def read(self, size):
        if not self.pending:
            time.sleep(0.120 if self.board.unplugged else self.timeout)
            return b""
        chunk = self.pending[:min(size, 11)]
        del self.pending[:len(chunk)]
        if not self.pending:
            self.board.events.append((time.perf_counter(), self.board.slot, "read", self.command))
        return chunk

    def close(self):
        self.closed = True


class UsbOpenLoopTest(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory(dir=Path(__file__).resolve().parent)
        self.addCleanup(temp.cleanup)
        self.boards = Path(temp.name) / "boards.json"
        self.boards.write_text(json.dumps({"boards": [
            {"slot": slot, "serial": f"{slot:012X}"} for slot in range(1, 7)
        ]}), encoding="utf-8")
        self.events = []
        self.devices = [BoardModel(slot, self.events) for slot in range(1, 7)]
        self.ports = [SimpleNamespace(device=f"COM{slot}", serial_number=f"{slot:012X}",
                                      vid=ODRIVE_USB_ID[0], pid=ODRIVE_USB_ID[1]) for slot in range(1, 7)]
        self.streams = []

    def _open(self, *, port, timeout, **_kwargs):
        self.assertFalse(any(stream.port == port and not stream.closed for stream in self.streams))
        stream = SerialPort(self.devices[int(port[3:]) - 1], port, timeout)
        self.streams.append(stream)
        return stream

    def link(self, *, ready=True):
        group = OpenLoopLink(self.boards, drivers=lambda: (self._open, lambda: self.ports))
        group.start()
        self.addCleanup(self.finish, group)
        if ready:
            self.until(group, lambda view: view["ready"])
        return group

    def finish(self, group):
        group.close()
        group.thread.join(2)
        group.directory.thread.join(0.6)
        self.assertFalse(group.thread.is_alive())
        self.assertTrue(all(stream.closed for stream in self.streams))

    def until(self, group, predicate, seconds=2):
        deadline = time.perf_counter() + seconds
        while time.perf_counter() < deadline:
            snapshot = group.snapshot()
            if predicate(snapshot):
                return snapshot
            time.sleep(0.006)
        self.fail(group.snapshot())

    def test_common_due_after_every_ack_and_zero_axis_remains_unarmed(self):
        group = self.link()
        self.assertTrue(group.run(DEFAULT_ROWS, 3000))
        self.assertFalse(group.run(DEFAULT_ROWS, 3000))
        snapshot = self.until(group, lambda view: view["state"] == "complete")
        self.assertEqual([row["travelled_rad"] for row in snapshot["boards"]], [row[0] for row in DEFAULT_ROWS])
        self.assertTrue(all(row["phase"] == 4 and not row["armed"] for row in snapshot["boards"]))
        prep_acks = [time_ for time_, _, op, cmd in self.events if op == "read" and cmd == OpenCommand.PREPARE]
        start_writes = [time_ for time_, _, op, cmd in self.events if op == "write" and cmd == OpenCommand.START_AT]
        start_acks = [time_ for time_, _, op, cmd in self.events if op == "read" and cmd == OpenCommand.START_AT]
        heartbeat_writes = [time_ for time_, _, op, cmd in self.events if op == "write" and cmd == OpenCommand.HEARTBEAT]
        self.assertEqual((len(prep_acks), len(start_writes), len(start_acks)), (6, 6, 6))
        self.assertLessEqual(max(prep_acks), min(start_writes))
        self.assertLessEqual(max(start_acks), min(heartbeat_writes))
        self.assertEqual(self.devices[2].entered, [])
        normalized = [record[0] for model in self.devices if (record := model.entered)]
        self.assertEqual(len(normalized), 5)
        self.assertLessEqual(max(normalized) - min(normalized), 8)

    def test_lost_prepare_ack_never_schedules_group(self):
        self.devices[-1].no_ack = OpenCommand.PREPARE
        group = self.link()
        self.assertTrue(group.run(DEFAULT_ROWS, 3000))
        snapshot = self.until(group, lambda view: view["state"] == "fault")
        self.assertIn("准备失败", snapshot["reason"])
        self.assertTrue(snapshot["stop_confirmed"])
        self.assertFalse(any(cmd == OpenCommand.START_AT for _, _, op, cmd in self.events if op == "write"))

    def test_lost_schedule_ack_never_supplies_first_heartbeat(self):
        self.devices[1].no_ack = OpenCommand.START_AT
        group = self.link()
        self.assertTrue(group.run(DEFAULT_ROWS, 3000))
        snapshot = self.until(group, lambda view: view["state"] == "fault")
        self.assertIn("定时启动失败", snapshot["reason"])
        self.assertTrue(snapshot["stop_confirmed"])
        self.assertFalse(any(data[3] == OpenCommand.HEARTBEAT for data in self.events))
        self.assertTrue(all(not model.entered for model in self.devices))

    def test_host_pause_past_heartbeat_cutoff_never_authorizes_start(self):
        group = self.link()
        monitor = group._monitor

        def resume_late(epoch, channels, due, duration_ms):
            time.sleep(max(0.0, due - 0.020 - time.perf_counter()))
            monitor(epoch, channels, due, duration_ms)

        group._monitor = resume_late
        self.assertTrue(group.run(DEFAULT_ROWS, 3000))
        snapshot = self.until(group, lambda view: view["state"] == "fault")
        self.assertIn("首个组心跳发送窗口", snapshot["reason"])
        self.assertFalse(any(data[3] == OpenCommand.HEARTBEAT for data in self.events))
        self.assertTrue(all(not model.entered for model in self.devices))

    def test_one_blocked_port_does_not_delay_peer_stop_and_remains_unconfirmed(self):
        for model in self.devices:
            model.motion_time = 1
        group = self.link()
        self.assertTrue(group.run(DEFAULT_ROWS, 3000))
        self.until(group, lambda view: view["state"] == "running")
        dropped_at = time.perf_counter()
        self.devices[0].unplugged = True
        snapshot = self.until(group, lambda view: view["state"] == "fault")
        stops = [(stamp, slot) for stamp, slot, op, cmd in self.events if op == "write"
                 and cmd == OpenCommand.STOP and slot != 1]
        self.assertEqual({slot for _, slot in stops}, {2, 3, 4, 5, 6})
        self.assertLess(max(stamp for stamp, _ in stops) - dropped_at, 0.160)
        self.assertFalse(snapshot["stop_confirmed"])
        self.assertIn("停止未确认", snapshot["reason"])
        self.assertFalse(group.run(DEFAULT_ROWS, 3000))

    def test_old_firmware_remains_visible_but_does_not_allow_motion(self):
        self.devices[-1].old_firmware = True
        group = self.link(ready=False)
        snapshot = self.until(group, lambda view: all(row["connected"] for row in view["boards"]))
        self.assertIn("需更新", snapshot["boards"][-1]["fault"])
        self.assertFalse(group.run(DEFAULT_ROWS, 3000))

    def test_manual_stop_and_readback_do_not_restart(self):
        for model in self.devices:
            model.motion_time = 1
        group = self.link()
        self.assertTrue(group.run(DEFAULT_ROWS, 3000))
        self.until(group, lambda view: view["state"] == "running")
        group.stop()
        snapshot = self.until(group, lambda view: view["state"] == "stopped")
        self.assertTrue(snapshot["stop_confirmed"])
        self.assertTrue(all(row["axis_state"] == 1 and not row["armed"] for row in snapshot["boards"]))
        self.until(group, lambda view: view["ready"])
        self.assertEqual(sum(data[2:] == ("write", OpenCommand.START_AT) for data in self.events), 6)


if __name__ == "__main__":
    unittest.main()
