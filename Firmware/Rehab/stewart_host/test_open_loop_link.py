import json
from pathlib import Path
import tempfile
import threading
import time
from types import SimpleNamespace
import unittest
import zlib

from fault_history import FaultHistory
from open_loop_contract import InputGuard, connection_signature
from open_loop_link import EPOCH, PREPARE, START_AT, STATUS, OpenCommand, OpenLoopLink, OpenPhase
from open_loop_panel import make_profile
from platform_link import clock_ms
from rh_transport import Command, HEADER, HELLO_REPLY, IDENTITY, WORD
from usb_link import DIAGNOSTICS, ODRIVE_USB_ID, USB_WRITE_TIMEOUT


DEFAULT_ROWS = [(25, 20, 10, 1, 1), (-12.5, -10, 5, 1, 1), (0, 0, 0, 0, 0),
                (25, 20, 10, 1, 1), (25, 20, 10, 1, 1), (25, 20, 10, 1, 1)]


def custom_lift_profile():
    boards = [dict(serial=f"{slot:012X}", extend_sign=(-1)**slot, current_a=1, ramp_s=1)
              for slot in range(1, 7)]
    return make_profile({"calibration": {}}, {"boards": boards}, "Z 升降", 1, "5000", "200")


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
        self.prepares = []
        self.stop_fraction = 0.0
        self.fault_cleared = False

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
        if self.phase == OpenPhase.ACTIVE:
            if time.perf_counter() - self.last_heartbeat >= 0.200:
                self.phase, self.outcome = OpenPhase.FAULT, 4
            elif elapsed_ms / 1000 >= self.motion_time:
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
            quiescent = self.phase in (OpenPhase.IDLE, OpenPhase.COMPLETE, OpenPhase.STOPPED, OpenPhase.FAULT)
            faulted = self.phase == OpenPhase.FAULT and not self.fault_cleared
            flags = int(armed) | (2 if quiescent and not faulted else 0) | (4 if quiescent else 0)
            body = STATUS.pack(1, now, self.epoch, self.phase, self.started, 9 if armed else 1,
                               flags, int(faulted), self.outcome, self.target, self.travelled)
        elif command == OpenCommand.PREPARE:
            self.fault_cleared = False
            self.epoch, *self.prepared = PREPARE.unpack(payload)
            self.prepares.append((self.epoch, tuple(self.prepared), self.phase))
            self.target = self.prepared[0]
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
                if self.phase == OpenPhase.ACTIVE:
                    self.travelled = self.target * self.stop_fraction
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

    def link(self, *, ready=True, history=None):
        group = OpenLoopLink(self.boards, drivers=lambda: (self._open, lambda: self.ports), fault_history=history)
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

    def test_clear_selected_idle_board_blocks_motion_until_fresh_readback(self):
        serial = "000000000001"
        self.devices[0].phase = OpenPhase.FAULT
        group = self.link(ready=False)
        self.assertTrue(group.select_single(serial))
        before = self.until(group, lambda view: view["single_clear_ready"])
        self.assertFalse(before["single_ready"])
        self.assertTrue(before["single"]["fault"])

        started, finish = threading.Event(), threading.Event()
        calls = []

        def clear(selected):
            calls.append(selected)
            started.set()
            if not finish.wait(1):
                raise RuntimeError("Simulated fault clear timed out")
            self.devices[0].phase = OpenPhase.IDLE
            return "故障已清除"

        self.assertFalse(group.clear_single("000000000002", clear))
        self.assertTrue(group.clear_single(serial, clear))
        self.assertTrue(started.wait(1))
        self.assertTrue(group.snapshot()["busy"])
        self.assertFalse(group.select_single("000000000002"))
        self.assertFalse(group.clear_single(serial, clear))
        self.assertFalse(group.run(DEFAULT_ROWS, 3000))
        self.assertIsNone(group.run_single(serial, DEFAULT_ROWS[0], 3000))
        finish.set()
        after = self.until(group, lambda view: view["single_ready"] and not view["busy"])
        self.assertEqual(after["clear_notice"], "故障已清除")
        self.assertEqual(calls, [serial])
        self.assertFalse(after["single"]["fault"])
        self.assertIsNone(after["single_result"])
        self.assertFalse(any(event[3] in (OpenCommand.PREPARE, OpenCommand.START_AT, OpenCommand.HEARTBEAT)
                             for event in self.events))

    def test_clear_callback_error_reports_fault_and_does_not_enable_start(self):
        serial = "000000000001"
        self.devices[0].phase = OpenPhase.FAULT
        group = self.link(ready=False)
        self.assertTrue(group.select_single(serial))
        self.until(group, lambda view: view["single_clear_ready"])

        def reject(_serial):
            raise RuntimeError("母线仍欠压")

        self.assertTrue(group.clear_single(serial, reject))
        after = self.until(group, lambda view: not view["busy"])
        self.assertIn("母线仍欠压", after["clear_notice"])
        self.assertIn("板端故障", after["clear_notice"])
        self.assertFalse(after["single_ready"])

    def test_windows_style_port_settings_are_fixed_and_empty_reads_retry(self):
        class FixedSerialPort(SerialPort):
            def __setattr__(self, name, value):
                if name == "write_timeout" or (name == "timeout" and hasattr(self, name)):
                    raise AssertionError("Request must not reconfigure a Windows CDC port")
                super().__setattr__(name, value)

            def write(self, packet):
                self.empty_first_read = True
                return super().write(packet)

            def read(self, size):
                if self.empty_first_read:
                    self.empty_first_read = False
                    return b""
                return super().read(size)

        def open_fixed(*, port, timeout, write_timeout, **_kwargs):
            self.assertEqual(timeout, 0)
            self.assertEqual(write_timeout, USB_WRITE_TIMEOUT)
            stream = FixedSerialPort(self.devices[int(port[3:]) - 1], port, timeout)
            self.streams.append(stream)
            return stream

        self._open = open_fixed
        group = self.link()
        self.assertTrue(group.run(DEFAULT_ROWS, 3000))
        self.until(group, lambda view: view["state"] == "complete")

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

    def test_session_origin_waits_for_all_boards_then_reverses_each_completed_profile(self):
        self.devices[-1].unplugged = True
        group = self.link(ready=False)
        self.assertFalse(group.mark_home())
        self.devices[-1].unplugged = False
        self.until(group, lambda view: view["ready"])
        self.assertFalse(group.return_home())
        self.assertTrue(group.mark_home())
        self.assertTrue(group.snapshot()["home_marked"])
        self.assertFalse(group.return_home())

        second_rows, second_duration = custom_lift_profile()
        for count, (rows, duration) in enumerate(((DEFAULT_ROWS, 3000), (second_rows, second_duration)), 1):
            self.assertTrue(group.run(rows, duration))
            finished = self.until(group, lambda view: view["ready"] and view["home_steps"] == count)
            self.assertEqual(finished["state"], "complete")

        self.assertTrue(group.return_home())
        self.assertFalse(group.mark_home())
        finished = self.until(group, lambda view: view["ready"] and view["home_steps"] == 0)
        self.assertTrue(finished["home_marked"] and finished["returning"] and finished["stop_confirmed"])
        self.assertFalse(group.return_home())
        batch_epochs = set()
        for board, first, second in zip(self.devices, DEFAULT_ROWS, second_rows):
            first_reverse = (-first[0], -first[1], *first[2:], 3000)
            second_reverse = (-second[0], -second[1], *second[2:], second_duration)
            self.assertEqual([p for _, p, _ in board.prepares],
                             [(*first, 3000), (*second, second_duration), second_reverse, first_reverse])
            self.assertTrue(all(phase == OpenPhase.COMPLETE for _, _, phase in board.prepares[1:]))
            batch_epochs.add(tuple(epoch for epoch, _, _ in board.prepares))
        epochs, = batch_epochs
        self.assertEqual(len(set(epochs)), 4)
        self.assertEqual(len(self.devices[2].entered), 2)

    def test_marking_again_discards_history_and_single_move_invalidates_origin(self):
        group = self.link()
        self.assertTrue(group.mark_home())
        self.assertTrue(group.run(DEFAULT_ROWS, 3000))
        self.until(group, lambda view: view["ready"] and view["home_steps"] == 1)
        self.assertTrue(group.mark_home())
        self.assertEqual(group.snapshot()["home_steps"], 0)
        self.assertFalse(group.return_home())
        serial = "000000000001"
        self.assertTrue(group.select_single(serial))
        self.until(group, lambda view: view["single_ready"])
        self.assertIsNotNone(group.run_single(serial, DEFAULT_ROWS[0], 3000))
        finished = self.until(group, lambda view: view["single_ready"] and view["state"] == "complete")
        self.assertFalse(finished["home_marked"])
        self.assertFalse(group.return_home())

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
        rows, duration = custom_lift_profile()
        self.assertTrue(group.run(rows, duration))
        self.until(group, lambda view: view["state"] == "running")
        self.assertEqual([board.prepared for board in self.devices], [list((*row, duration)) for row in rows])
        group.stop()
        snapshot = self.until(group, lambda view: view["state"] == "stopped")
        self.assertTrue(snapshot["stop_confirmed"])
        self.assertTrue(all(row["axis_state"] == 1 and not row["armed"] for row in snapshot["boards"]))
        self.until(group, lambda view: view["ready"])
        self.assertEqual(sum(data[2:] == ("write", OpenCommand.START_AT) for data in self.events), 6)

    def test_usb_can_return_mixed_partial_completed_and_zero_targets(self):
        for board in self.devices:
            board.motion_time = 1
        self.devices[0].motion_time = 0.01
        self.devices[1].stop_fraction = 0.4
        self.devices[3].stop_fraction = 0.2
        group = self.link()
        self.assertTrue(group.mark_home())
        self.assertTrue(group.run(DEFAULT_ROWS, 3000))
        self.until(group, lambda view: view["state"] == "running" and view["boards"][0]["outcome"] == 1)
        group.stop()
        stopped = self.until(group, lambda view: view["state"] == "stopped" and view["ready"])
        self.assertTrue(stopped["home_marked"] and stopped["stop_confirmed"])
        self.assertEqual(stopped["home_steps"], 1)
        self.assertEqual([len(board.prepares) for board in self.devices], [1] * 6)
        for board in self.devices:
            board.motion_time = 0.1
        self.assertTrue(group.return_home())
        self.until(group, lambda view: view["ready"] and view["home_steps"] == 0)
        returned = [board.prepared for board in self.devices]
        self.assertEqual([row[0] for row in returned], [-25, 5, 0, -5, 0, 0])
        self.assertTrue(all(returned[index][:5] == [0] * 5 for index in (2, 4, 5)))
        for index in (0, 1, 3):
            row, original = returned[index], DEFAULT_ROWS[index]
            self.assertEqual(row[3:5], list(original[3:5]))
            self.assertLessEqual(abs(row[1]), abs(original[1]))
            self.assertLessEqual(row[2], original[2])
            self.assertAlmostEqual(abs(row[1] / row[0]), abs(returned[0][1] / returned[0][0]), places=6)
            self.assertAlmostEqual(row[2] / abs(row[0]), returned[0][2] / abs(returned[0][0]), places=6)

    def test_usb_fault_clear_preserves_partial_session_origin(self):
        for board in self.devices:
            board.motion_time = 1
        first = self.devices[0]
        serial = "000000000001"
        group = self.link()
        self.assertTrue(group.select_single(serial))
        self.assertTrue(group.mark_home())
        self.assertTrue(group.run(DEFAULT_ROWS, 3000))
        self.until(group, lambda view: view["state"] == "running")
        first.travelled, first.outcome, first.phase = 5, 6, OpenPhase.FAULT
        stopped = self.until(group, lambda view: view["state"] == "fault" and not view["busy"])
        self.assertTrue(stopped["home_marked"] and stopped["stop_confirmed"])
        self.assertTrue(stopped["single_clear_ready"])
        self.assertFalse(group.return_home())

        def clear(selected):
            self.assertEqual(selected, serial)
            first.fault_cleared = True
            return "cleared"

        self.assertTrue(group.clear_single(serial, clear))
        ready = self.until(group, lambda view: view["ready"])
        self.assertEqual(ready["home_steps"], 1)
        self.assertEqual([len(board.prepares) for board in self.devices], [1] * 6)
        first.motion_time = 0.1
        self.assertTrue(group.return_home())
        self.until(group, lambda view: view["ready"] and view["home_steps"] == 0)
        self.assertEqual([board.prepared[0] for board in self.devices], [-5, 0, 0, 0, 0, 0])

    def test_only_one_registered_board_is_enough_for_single_motion(self):
        self.ports[:] = self.ports[1:2]
        group = self.link(ready=False)
        serial = "000000000002"
        self.assertTrue(group.select_single(serial))
        ready = self.until(group, lambda view: view["single_ready"])
        self.assertFalse(ready["ready"])
        self.assertEqual(ready["single"]["port"], "COM2")
        job = group.run_single(serial, DEFAULT_ROWS[1], 3000)
        self.assertIsNotNone(job)
        accepted = group.snapshot()
        self.assertTrue(accepted["busy"])
        self.assertEqual(accepted["job_id"], job)
        self.assertEqual(accepted["run_serial"], serial)
        self.assertFalse(group.select_single("000000000003"))
        self.assertFalse(group.run(DEFAULT_ROWS, 3000))
        self.assertIsNone(group.run_single(serial, DEFAULT_ROWS[0], 3000))
        complete = self.until(group, lambda view: view["state"] == "complete")
        self.assertFalse(complete["busy"])
        self.assertEqual(complete["single"]["travelled_rad"], -12.5)
        self.assertEqual(complete["single"]["axis_state"], 1)
        self.assertFalse(complete["single"]["armed"])
        self.assertEqual({slot for _, slot, _, _ in self.events}, {2})

    def test_selected_unregistered_board_can_run_without_changing_registration(self):
        config = json.loads(self.boards.read_text(encoding="utf-8"))
        config["boards"][5]["serial"] = ""
        self.boards.write_text(json.dumps(config), encoding="utf-8")
        group = self.link(ready=False)
        serial = "000000000006"
        self.assertTrue(group.select_single(serial))
        ready = self.until(group, lambda view: view["single_ready"])
        self.assertIn(serial, ready["unregistered"])
        self.assertEqual(ready["single"]["slot"], 0)
        self.assertNotIn("dev-1", ready["single"]["transport_detail"])
        self.assertFalse(ready["boards"][5]["serial"])
        self.assertIsNotNone(group.run_single(serial, DEFAULT_ROWS[0], 3000))
        self.until(group, lambda view: view["state"] == "complete")
        writes = {slot for _, slot, op, cmd in self.events
                  if op == "write" and OpenCommand.PREPARE <= cmd <= OpenCommand.STOP}
        self.assertEqual(writes, {6})
        self.assertTrue(group.select_single("000000000001"))
        self.until(group, lambda view: view["single_ready"] and view["single"]["slot"] == 1)
        self.assertTrue(all(stream.closed for stream in self.streams if stream.port == "COM6"))
        self.assertEqual(json.loads(self.boards.read_text(encoding="utf-8")), config)

    def test_single_monitor_reads_peers_but_motion_and_stop_only_use_target(self):
        group = self.link()
        self.devices[0].motion_time = 1
        serial = "000000000001"
        self.assertTrue(group.select_single(serial))
        self.until(group, lambda view: view["single_ready"])
        self.assertIsNotNone(group.run_single(serial, DEFAULT_ROWS[0], 3000))
        self.until(group, lambda view: view["state"] == "running")
        since = time.perf_counter()
        time.sleep(0.52)
        group.stop()
        done = self.until(group, lambda view: view["state"] == "stopped")
        self.assertTrue(done["stop_confirmed"])
        self.assertEqual(done["single"]["axis_state"], 1)
        self.assertFalse(done["single"]["armed"])
        writes = {slot for _, slot, op, cmd in self.events
                  if op == "write" and OpenCommand.PREPARE <= cmd <= OpenCommand.STOP}
        self.assertEqual(writes, {1})
        peer_status = {slot for stamp, slot, op, cmd in self.events
                       if stamp >= since and op == "write" and cmd == OpenCommand.STATUS and slot != 1}
        self.assertEqual(peer_status, set(range(2, 7)))

    def test_guarded_keyboard_single_stops_when_registered_peer_faults(self):
        history = FaultHistory(self.boards.parent / "faults")
        self.addCleanup(history.close)
        group = self.link(history=history)
        self.devices[0].motion_time = 2.0
        serial = "000000000001"
        self.assertTrue(group.select_single(serial))
        ready = self.until(group, lambda view: view["single_ready"])
        guard = InputGuard(ready["job_id"], connection_signature(ready["boards"]))
        self.assertIsNotNone(group.run_single(serial, DEFAULT_ROWS[0], 3000, check_surroundings=True, guard=guard))
        self.until(group, lambda view: view["state"] == "running")
        self.devices[2].phase = OpenPhase.FAULT
        done = self.until(group, lambda view: not view["busy"] and view["state"] == "fault")
        self.assertTrue(done["stop_confirmed"])
        self.assertIn("通道 3", done["reason"])
        self.assertEqual(self.devices[0].phase, OpenPhase.STOPPED)
        writes = {slot for _, slot, op, cmd in self.events
                  if op == "write" and OpenCommand.PREPARE <= cmd <= OpenCommand.STOP}
        self.assertEqual(writes, {1})
        self.assertTrue(done["single_ready"])
        self.assertIsNone(group.run_single(serial, DEFAULT_ROWS[0], 3000, check_surroundings=True))
        self.assertTrue(history.flush(1))
        record, = history.records()
        first, = (row for row in record["rods"] if row["role"] == "first_reported")
        self.assertEqual(first["slot"], 3)
        self.assertEqual(first["faults"]["platform"], 1)

    def test_keyboard_guard_rejects_after_other_batch_completed(self):
        group = self.link()
        initial = group.snapshot()
        guard = InputGuard(initial["job_id"], connection_signature(initial["boards"]))
        self.assertTrue(group.run(DEFAULT_ROWS, 1200))
        done = self.until(group, lambda view: view["state"] == "complete" and view["ready"])
        self.assertNotEqual(done["job_id"], guard.job_id)
        self.assertFalse(group.run(DEFAULT_ROWS, 1200, guard=guard))
        self.assertEqual([len(board.prepares) for board in self.devices], [1] * 6)

    def test_single_drop_locks_out_motion_until_readback_and_never_restarts(self):
        group = self.link()
        self.devices[0].motion_time = 1
        serial = "000000000001"
        self.assertTrue(group.select_single(serial))
        self.until(group, lambda view: view["single_ready"])
        self.assertIsNotNone(group.run_single(serial, DEFAULT_ROWS[0], 3000))
        self.until(group, lambda view: view["state"] == "running")
        self.devices[0].unplugged = True
        lost = self.until(group, lambda view: view["state"] == "fault")
        self.assertTrue(lost["busy"])
        self.assertFalse(lost["stop_confirmed"])
        self.assertFalse(group.run(DEFAULT_ROWS, 3000))
        self.assertIsNone(group.run_single(serial, DEFAULT_ROWS[0], 3000))
        self.assertFalse(group.select_single("000000000002"))
        self.devices[0].unplugged = False
        recovered = self.until(group, lambda view: view["stop_confirmed"], seconds=3)
        self.assertFalse(recovered["busy"])
        self.assertFalse(recovered["single_ready"])
        self.assertEqual(recovered["single"]["phase"], OpenPhase.FAULT)
        self.assertEqual(recovered["single"]["axis_state"], 1)
        self.assertFalse(recovered["single"]["armed"])
        schedules = [(slot, cmd) for _, slot, op, cmd in self.events if op == "write" and cmd == OpenCommand.START_AT]
        self.assertEqual(schedules, [(1, OpenCommand.START_AT)])

    def test_single_schedule_rejection_never_supplies_first_heartbeat(self):
        group = self.link()
        serial = "000000000001"
        self.assertTrue(group.select_single(serial))
        self.until(group, lambda view: view["single_ready"])
        self.devices[0].no_ack = OpenCommand.START_AT
        self.assertIsNotNone(group.run_single(serial, DEFAULT_ROWS[0], 3000))
        failed = self.until(group, lambda view: view["state"] == "fault")
        self.assertTrue(failed["stop_confirmed"])
        self.assertFalse(any(cmd == OpenCommand.HEARTBEAT for _, _, _, cmd in self.events))
        self.assertEqual(self.devices[0].entered, [])

    def test_single_terminal_snapshot_survives_later_link_loss(self):
        group = self.link()
        serial = "000000000001"
        self.assertTrue(group.select_single(serial))
        self.until(group, lambda view: view["single_ready"])
        job = group.run_single(serial, (25, 20, 10, 1, 1), 3000)
        self.assertIsNotNone(job)
        complete = self.until(group, lambda view: view["state"] == "complete")["single_result"]
        self.assertEqual(complete["travelled_rad"], 25)
        self.devices[0].unplugged = True
        lost = self.until(group, lambda view: not view["single"]["connected"])
        self.assertEqual(lost["single_result"], complete)

    def test_single_rejects_invalid_ranges_and_unverified_serials(self):
        group = self.link()
        serial = "000000000001"
        self.assertTrue(group.select_single(serial))
        self.until(group, lambda view: view["single_ready"])
        for row in ((6000.00001, 20, 10, 1, 1), (25, -20, 10, 1, 1), (25, 451, 10, 1, 1),
                    (25, 20, 1e-100, 1, 1), (float("nan"), 20, 10, 1, 1)):
            with self.subTest(row=row), self.assertRaisesRegex(ValueError, "单杆"):
                group.run_single(serial, row, 3000)
        self.assertIsNone(group.run_single("000000000002", DEFAULT_ROWS[0], 3000))
        self.assertFalse(any(cmd == OpenCommand.PREPARE for _, _, _, cmd in self.events))

    def test_single_mismatched_firmware_identity_refuses_start(self):
        self.ports[:] = self.ports[:1]
        advertised = "00000000000A"
        self.ports[0].serial_number = advertised
        group = self.link(ready=False)
        self.assertTrue(group.select_single(advertised))
        invalid = self.until(group, lambda view: view["single"] and "序列号不符" in view["single"]["fault"])
        self.assertFalse(invalid["single"]["connected"])
        self.assertFalse(invalid["single_ready"])
        self.assertIsNone(group.run_single(advertised, DEFAULT_ROWS[0], 3000))
        self.assertFalse(any(cmd == OpenCommand.PREPARE for _, _, _, cmd in self.events))


if __name__ == "__main__":
    unittest.main()
