"""Loopback integration tests for the synchronized open-loop TCP transport."""

from contextlib import ExitStack
import json
from pathlib import Path
import socket
import socketserver
import tempfile
import threading
import time
import unittest
import zlib

from fault_history import FaultHistory
from open_loop_contract import InputGuard, connection_signature
from open_loop_link import STATUS, OpenCommand, OpenLoopLink, OpenPhase
from rh_transport import Command, HEADER, IDENTITY, WORD
from test_open_loop_link import BoardModel, DEFAULT_ROWS, custom_lift_profile
from usb_monitor import UsbMonitor
from usb_provision import BENCH_STATUS, BENCH_STATUS_COMMAND, BOARD_V13


class NetworkBoard(BoardModel):
    def __init__(self, slot, events):
        super().__init__(slot, events)
        self.reported_slot = self.reported_serial = slot
        self.reply_delay = 0
        self.system_fault = 0

    def handle(self, command, payload):
        if self.unplugged:
            return None
        if command == Command.GET_IDENTITY:
            self.events.append((time.perf_counter(), self.slot, "write", command))
            return WORD.pack(0) + IDENTITY.pack(self.reported_slot, self.reported_serial)
        if command == Command.BENCH_CLEAR_FAULTS:
            self.events.append((time.perf_counter(), self.slot, "write", command))
            if self.phase != OpenPhase.FAULT:
                return WORD.pack(10)
            self.system_fault, self.fault_cleared = 0, True
            return WORD.pack(0)
        if command == BENCH_STATUS_COMMAND:
            self.events.append((time.perf_counter(), self.slot, "write", command))
            armed = self.phase == OpenPhase.ACTIVE
            return WORD.pack(0) + BENCH_STATUS.pack(
                BOARD_V13, 6, 9 if armed else 1, 0, int(armed) | 6, 1, 0, 0, 0, 0, 0,
                0x800 if self.system_fault else 0, 24.0, 8.0, 28.0, 3.0, self.system_fault, 0, 0, 0, 0, 0)
        reply = super().handle(command, payload)
        if command == OpenCommand.STATUS and reply and self.system_fault:
            words = list(STATUS.unpack_from(reply, WORD.size))
            words[7] = 0x800
            return WORD.pack(0) + STATUS.pack(*words)
        return reply


class Handler(socketserver.StreamRequestHandler):
    def handle(self):
        self.request.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        model = self.server.board
        session_id = 100 + model.slot
        while True:
            header = self.rfile.read(HEADER.size)
            if not header:
                return
            magic, version, flags, length, command, session, sequence = HEADER.unpack(header)
            body = self.rfile.read(length)
            checksum = self.rfile.read(WORD.size)
            if ((magic, version, flags) != (b"RH", 1, 0) or length != len(body)
                    or len(checksum) != WORD.size or WORD.unpack(checksum)[0] != zlib.crc32(header + body)):
                return
            if session != (0 if command == Command.HELLO else session_id):
                return
            reply = model.handle(command, body)
            if reply is None:
                return
            if model.reply_delay:
                time.sleep(model.reply_delay)
            packet = HEADER.pack(magic, version, 1, len(reply), command, session_id, sequence) + reply
            try:
                self.request.sendall(packet + WORD.pack(zlib.crc32(packet)))
            except OSError:
                return
            model.events.append((time.perf_counter(), model.slot, "reply", command))


class BoardServer(socketserver.ThreadingTCPServer):
    daemon_threads = True


class MonitorEvents:
    def __init__(self):
        self.events = []

    def notify(self, event_type, **fields):
        self.events.append((event_type, fields))


class TcpOpenLoopTest(unittest.TestCase):
    def setUp(self):
        self.resources = ExitStack()
        self.addCleanup(self.resources.close)
        folder = Path(self.resources.enter_context(tempfile.TemporaryDirectory(dir=Path(__file__).resolve().parent)))
        self.boards_path = folder / "boards.json"
        self.events = []
        self.boards = [NetworkBoard(slot, self.events) for slot in range(1, 7)]
        self.addresses = {}
        self.register()

    def register(self, slots=range(1, 7)):
        self.boards_path.write_text(json.dumps({"boards": [
            {"slot": slot, "serial": f"{slot:012X}" if slot in slots else ""} for slot in range(1, 7)
        ]}), encoding="utf-8")

    def start(self, slots=range(1, 7), *, history=None, monitor=None):
        for slot in slots:
            server = self.resources.enter_context(BoardServer(("127.0.0.1", 0), Handler))
            server.board = self.boards[slot - 1]
            self.addresses[slot] = server.server_address
            thread = threading.Thread(target=server.serve_forever, kwargs={"poll_interval": 0.01}, daemon=True)
            thread.start()
            self.resources.callback(server.shutdown)
        link = OpenLoopLink(self.boards_path, ethernet=True,
                            address_for=lambda slot: self.addresses.get(slot, ("127.0.0.1", 0)),
                            fault_history=history, usb_monitor=monitor)
        link.start()
        self.resources.callback(self.finish, link)
        return link

    def finish(self, link):
        link.close()
        link.thread.join(2)
        self.assertFalse(link.thread.is_alive())

    def until(self, link, predicate, timeout=3):
        end = time.perf_counter() + timeout
        while time.perf_counter() < end:
            sample = link.snapshot()
            if predicate(sample):
                return sample
            time.sleep(0.005)
        self.fail(link.snapshot())

    def writes(self, command):
        return [slot for _, slot, kind, code in self.events if kind == "write" and code == command]

    def history(self):
        history = FaultHistory(self.boards_path.parent / "faults")
        self.resources.callback(history.close)
        return history

    def test_group_regen_fault_is_read_after_stop_and_all_peers_are_distinct(self):
        history = self.history()
        monitor = MonitorEvents()
        for board in self.boards:
            board.motion_time = 2.0
        link = self.start(history=history, monitor=monitor)
        self.until(link, lambda v: v["ready"])
        self.assertTrue(link.run([DEFAULT_ROWS[0]] * 6, 2500, action="Y", direction="反向"))
        self.until(link, lambda v: v["state"] == "running")
        self.boards[0].phase, self.boards[0].outcome = OpenPhase.FAULT, 6
        self.boards[0].travelled = 20.0
        self.boards[0].system_fault = 0x8
        result = self.until(link, lambda v: v["state"] == "fault" and not v["busy"])
        self.assertIn("母线回生过流", result["reason"])
        self.assertTrue(history.flush(1))
        event, = history.records()
        self.assertEqual((event["action"], event["direction"]), ("Y", "反向"))
        self.assertTrue(event["stop_confirmed"])
        first, *peers = event["rods"]
        self.assertEqual((first["role"], first["faults"]["system"], first["travelled_rad"]),
                         ("first_reported", 0x8, 20.0))
        self.assertTrue(all(rod["role"] == "group_stopped" for rod in peers))
        self.assertEqual(self.writes(BENCH_STATUS_COMMAND), [1])
        stop_times = [ts for ts, _, kind, cmd in self.events if kind == "write" and cmd == OpenCommand.STOP]
        reads = [ts for ts, _, kind, cmd in self.events if kind == "write" and cmd == BENCH_STATUS_COMMAND]
        self.assertGreater(reads[0], max(stop_times))
        recorded = dict(monitor.events)
        self.assertEqual(list(recorded), ["begin", "scheduled", "fault", "stop", "finish"])
        self.assertEqual({fields["key"] for fields in recorded.values()}, {recorded["begin"]["key"]})
        self.assertEqual(recorded["fault"]["fault_id"], event["id"])
        self.assertEqual(recorded["fault"]["first_reported_slots"], (1,))
        self.assertEqual(recorded["finish"]["batch"], event["batch"])

    def test_two_faults_in_same_poll_are_both_first_reported(self):
        history = self.history()
        for board in self.boards:
            board.motion_time = 2.0
        link = self.start(history=history)
        self.until(link, lambda v: v["ready"])
        self.assertTrue(link.run([DEFAULT_ROWS[0]] * 6, 2500))
        self.until(link, lambda v: v["state"] == "running")
        for board, fault in zip(self.boards[:2], (0x8, 0x4)):
            board.phase, board.outcome, board.system_fault = OpenPhase.FAULT, 6, fault
        self.until(link, lambda v: v["state"] == "fault" and not v["busy"])
        self.assertTrue(history.flush(1))
        event, = history.records()
        first = [rod for rod in event["rods"] if rod["role"] == "first_reported"]
        self.assertEqual([(rod["slot"], rod["faults"]["system"]) for rod in first], [(1, 8), (2, 4)])

    def test_six_independent_tcp_endpoints_schedule_common_time(self):
        entered, release = threading.Event(), threading.Event()

        class BlockedUsbMonitor(UsbMonitor):
            def _launch(self, now):
                entered.set()
                release.wait(5)
                self.retry_at = now + 60

        history = self.history()
        monitor = BlockedUsbMonitor(history)
        self.resources.callback(monitor.close)
        self.resources.callback(release.set)
        monitor.configure("000000000002")
        self.assertTrue(entered.wait(2))
        link = self.start(history=history, monitor=monitor)
        ready = self.until(link, lambda v: v["ready"])
        self.assertEqual(ready["unregistered"], ())
        self.assertEqual(ready["boards"][0]["port"], f"127.0.0.1:{self.addresses[1][1]}")
        self.assertTrue(link.run(DEFAULT_ROWS, 350))
        done = self.until(link, lambda v: v["state"] == "complete")
        self.assertTrue(done["stop_confirmed"])
        self.assertTrue(all(not row["armed"] and row["axis_state"] == 1 for row in done["boards"]))
        self.assertEqual([row["travelled_rad"] for row in done["boards"]], [row[0] for row in DEFAULT_ROWS])
        self.assertEqual(sorted(self.writes(OpenCommand.PREPARE)), list(range(1, 7)))
        self.assertEqual(sorted(self.writes(OpenCommand.START_AT)), list(range(1, 7)))
        self.assertTrue(self.writes(OpenCommand.HEARTBEAT))
        self.assertFalse(release.is_set())
        started = [board.entered[0] for board in self.boards if board.entered]
        self.assertEqual(len(started), 5)
        self.assertLessEqual(max(started) - min(started), 8)

    def test_custom_group_profile_can_be_stopped_over_tcp(self):
        for board in self.boards:
            board.motion_time = 1
        link = self.start()
        self.until(link, lambda v: v["ready"])
        rows, duration = custom_lift_profile()
        self.assertTrue(link.run(rows, duration))
        self.until(link, lambda v: v["state"] == "running")
        self.assertEqual([board.prepared for board in self.boards], [list((*row, duration)) for row in rows])
        link.stop()
        stopped = self.until(link, lambda v: v["state"] == "stopped")
        self.assertTrue(stopped["stop_confirmed"])
        self.assertEqual(set(self.writes(OpenCommand.STOP)), set(range(1, 7)))

    def test_session_return_over_tcp_negates_the_six_board_profile(self):
        link = self.start()
        self.until(link, lambda view: view["ready"])
        self.assertTrue(link.mark_home())
        self.assertTrue(link.run(DEFAULT_ROWS, 3000))
        self.until(link, lambda view: view["ready"] and view["home_steps"] == 1)
        self.assertTrue(link.return_home())
        finished = self.until(link, lambda view: view["ready"] and view["home_steps"] == 0)
        self.assertTrue(finished["returning"] and finished["stop_confirmed"])
        self.assertEqual([tuple(board.prepared) for board in self.boards],
                         [(-r[0], -r[1], *r[2:], 3000) for r in DEFAULT_ROWS])
        self.assertEqual(len(self.writes(OpenCommand.START_AT)), 12)
        self.assertEqual(self.boards[2].entered, [])

    def test_stop_during_session_return_can_resume_only_remaining_moves(self):
        monitor = MonitorEvents()
        link = self.start(monitor=monitor)
        self.until(link, lambda view: view["ready"])
        self.assertTrue(link.mark_home())
        for count in (1, 2):
            self.assertTrue(link.run(DEFAULT_ROWS, 3000))
            self.until(link, lambda view: view["ready"] and view["home_steps"] == count)
        for board in self.boards:
            board.motion_time = 1
            board.stop_fraction = 0.5
        self.assertTrue(link.return_home())
        self.until(link, lambda view: view["state"] == "running" and view["returning"])
        link.stop()
        stopped = self.until(link, lambda view: view["ready"] and view["state"] == "stopped")
        self.assertTrue(stopped["stop_confirmed"])
        self.assertTrue(stopped["home_marked"])
        self.assertEqual(stopped["home_steps"], 2)
        self.assertEqual(len(self.writes(OpenCommand.START_AT)), 18)
        self.assertEqual(set(self.writes(OpenCommand.STOP)), set(range(1, 7)))
        for board in self.boards:
            board.motion_time = 0.1
        self.assertTrue(link.return_home())
        self.until(link, lambda view: view["ready"] and view["home_steps"] == 0)
        self.assertEqual(len(self.writes(OpenCommand.START_AT)), 30)
        traces = [fields for event, fields in monitor.events if event == "finish"]
        self.assertEqual(len({fields["key"] for fields in traces}), 5)
        self.assertEqual(len({fields["batch"] for fields in traces}), 5)
        self.assertEqual([fields["result"] for fields in traces], ["complete", "complete", "stopped", "complete", "complete"])
        for board, row in zip(self.boards, DEFAULT_ROWS):
            self.assertEqual([move[1][0] for move in board.prepares],
                             [row[0], row[0], -row[0], -row[0] / 2, -row[0]])

    def test_tcp_fault_clear_keeps_partial_path_but_does_not_auto_start(self):
        for board in self.boards:
            board.motion_time = 1
            board.stop_fraction = 0.4
        faulted = self.boards[1]
        serial = "000000000002"
        link = self.start()
        self.until(link, lambda view: view["ready"])
        self.assertTrue(link.select_single(serial))
        self.assertTrue(link.mark_home())
        self.assertTrue(link.run(DEFAULT_ROWS, 3000))
        self.until(link, lambda view: view["state"] == "running")
        faulted.travelled, faulted.outcome, faulted.phase = -3, 6, OpenPhase.FAULT
        stopped = self.until(link, lambda view: view["state"] == "fault" and not view["busy"])
        self.assertTrue(stopped["home_marked"] and stopped["stop_confirmed"])
        self.assertTrue(stopped["single_clear_ready"])
        self.assertFalse(link.return_home())
        self.assertTrue(link.clear_single(serial))
        ready = self.until(link, lambda view: view["ready"])
        self.assertEqual(ready["home_steps"], 1)
        self.assertEqual(len(self.writes(OpenCommand.START_AT)), 6)
        for board in self.boards:
            board.motion_time = 0.1
        self.assertTrue(link.return_home())
        self.until(link, lambda view: view["ready"] and view["home_steps"] == 0)
        self.assertEqual([board.prepared[0] for board in self.boards], [-10, 3, 0, -10, -10, -10])

    def test_tcp_wrong_batch_after_stop_invalidates_partial_path(self):
        for board in self.boards:
            board.motion_time = 1
            board.stop_fraction = 0.5
        link = self.start()
        self.until(link, lambda view: view["ready"])
        self.assertTrue(link.mark_home())
        self.assertTrue(link.run(DEFAULT_ROWS, 3000))
        self.until(link, lambda view: view["state"] == "running")
        board = self.boards[0]
        board.epoch ^= 1
        board.phase, board.outcome = OpenPhase.STOPPED, 2
        stopped = self.until(link, lambda view: view["state"] == "fault" and not view["busy"])
        self.assertTrue(stopped["stop_confirmed"])
        self.assertFalse(stopped["home_marked"])
        self.assertFalse(link.return_home())
        self.assertEqual(len(self.writes(OpenCommand.START_AT)), 6)

    def test_idle_reconnect_does_not_revalidate_the_session_origin(self):
        link = self.start()
        self.until(link, lambda view: view["ready"])
        self.assertTrue(link.mark_home())
        self.assertTrue(link.run(DEFAULT_ROWS, 3000))
        self.until(link, lambda view: view["ready"] and view["home_steps"] == 1)
        self.boards[0].unplugged = True
        self.until(link, lambda view: not view["boards"][0]["connected"] and not view["home_marked"])
        self.boards[0].unplugged = False
        reconnected = self.until(link, lambda view: view["ready"])
        self.assertFalse(reconnected["home_marked"])
        self.assertEqual(reconnected["home_steps"], 0)
        self.assertFalse(link.return_home())
        self.assertEqual(len(self.writes(OpenCommand.START_AT)), 6)

    def test_tcp_heartbeat_allows_measured_round_trip_for_heartbeat_and_status(self):
        self.register((2,))
        self.boards[1].reply_delay = 0.025
        self.boards[1].motion_time = 0.35
        link = self.start((2,))
        self.assertTrue(link.select_single("000000000002"))
        self.until(link, lambda view: view["single_ready"])
        self.assertIsNotNone(link.run_single("000000000002", DEFAULT_ROWS[1], 1000))
        self.until(link, lambda view: view["state"] == "complete")
        self.assertGreaterEqual(len(self.writes(OpenCommand.HEARTBEAT)), 4)

    def test_single_can_clear_and_operate_without_six_boards(self):
        self.register((2,))
        self.boards[1].phase = OpenPhase.FAULT
        link = self.start((2,))
        self.assertFalse(link.select_single("000000000003"))
        self.assertTrue(link.select_single("000000000002"))
        self.until(link, lambda v: v["single_clear_ready"])
        self.assertFalse(link.snapshot()["single_ready"])
        self.assertTrue(link.clear_single("000000000002"))
        sample = self.until(link, lambda v: v["single_ready"])
        self.assertIn("清故障已回执", sample["clear_notice"])
        self.assertEqual(self.writes(Command.BENCH_CLEAR_FAULTS), [2])
        self.assertFalse(self.writes(OpenCommand.START_AT))
        self.assertIsNotNone(link.run_single("000000000002", DEFAULT_ROWS[1], 350))
        self.until(link, lambda v: v["state"] == "complete")
        self.assertEqual(self.writes(OpenCommand.START_AT), [2])
        self.assertTrue(all(slot == 2 for slot in self.writes(OpenCommand.HEARTBEAT)))

    def test_guarded_keyboard_single_accepts_a_standalone_registered_rod_over_tcp(self):
        self.register((2,))
        link = self.start((2,))
        serial = "000000000002"
        self.assertTrue(link.select_single(serial))
        sample = self.until(link, lambda v: v["single_ready"])
        guard = InputGuard(sample["job_id"], connection_signature(sample["boards"]))
        self.assertIsNotNone(link.run_single(serial, DEFAULT_ROWS[1], 600, check_surroundings=True, guard=guard))
        complete = self.until(link, lambda v: not v["busy"] and v["state"] == "complete")
        self.assertTrue(complete["stop_confirmed"])
        self.assertEqual(self.writes(OpenCommand.START_AT), [2])

    def test_disconnect_sends_stop_to_healthy_peers_without_restart(self):
        for board in self.boards:
            board.motion_time = 2
        history = self.history()
        link = self.start(history=history)
        self.until(link, lambda v: v["ready"])
        self.assertTrue(link.run(DEFAULT_ROWS, 2500))
        self.until(link, lambda v: v["state"] == "running")
        self.boards[0].unplugged = True
        result = self.until(link, lambda v: v["state"] == "fault")
        self.assertFalse(result["stop_confirmed"])
        self.assertEqual(sorted(set(self.writes(OpenCommand.STOP)) - {1}), [2, 3, 4, 5, 6])
        self.assertFalse(link.snapshot()["ready"])
        self.assertEqual(sorted(self.writes(OpenCommand.START_AT)), list(range(1, 7)))
        self.assertTrue(history.flush(1))
        event, = history.records()
        self.assertFalse(event["stop_confirmed"])
        self.assertEqual(event["rods"][0]["role"], "first_reported")
        self.assertFalse(self.writes(BENCH_STATUS_COMMAND))
        self.boards[0].phase, self.boards[0].outcome = OpenPhase.FAULT, 3
        self.boards[0].unplugged = False
        self.until(link, lambda v: v["stop_confirmed"] and not v["busy"])
        self.assertTrue(history.flush(1))
        recovered, = history.records()
        self.assertEqual(recovered["id"], event["id"])
        self.assertTrue(recovered["stop_confirmed"])
        self.assertEqual(recovered["rods"][0]["details"]["readback"]["details"]["source"], "tcp_bench_status")

    def test_missing_schedule_reply_never_sends_first_heartbeat(self):
        self.boards[0].no_ack = OpenCommand.START_AT
        link = self.start()
        self.until(link, lambda v: v["ready"])
        self.assertTrue(link.run(DEFAULT_ROWS, 350))
        result = self.until(link, lambda v: v["state"] == "fault")
        self.assertIn("定时启动失败", result["reason"])
        self.assertFalse(self.writes(OpenCommand.HEARTBEAT))
        self.assertFalse(any(board.entered for board in self.boards))

    def test_identity_mismatch_and_legacy_are_not_motion_ready(self):
        self.boards[0].reported_slot = 2
        self.boards[1].reported_serial = 6
        self.boards[2].old_firmware = True
        link = self.start()
        result = self.until(link, lambda v: (
            all("身份不匹配" in row["fault"] for row in v["boards"][:2]) and v["boards"][2]["connected"]))
        self.assertFalse(result["ready"])
        self.assertFalse(result["boards"][0]["connected"])
        self.assertFalse(result["boards"][1]["connected"])
        self.assertIn("更新支持网口开环", result["boards"][2]["fault"])
        self.assertFalse(link.run(DEFAULT_ROWS, 350))


if __name__ == "__main__":
    unittest.main()
