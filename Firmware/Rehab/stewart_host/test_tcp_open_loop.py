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

from open_loop_link import OpenCommand, OpenLoopLink, OpenPhase
from rh_transport import Command, HEADER, IDENTITY, WORD
from test_open_loop_link import BoardModel, DEFAULT_ROWS


class NetworkBoard(BoardModel):
    def __init__(self, slot, events):
        super().__init__(slot, events)
        self.reported_slot = self.reported_serial = slot
        self.reply_delay = 0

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
            self.phase, self.outcome = OpenPhase.IDLE, 0
            return WORD.pack(0)
        return super().handle(command, payload)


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

    def start(self, slots=range(1, 7)):
        for slot in slots:
            server = self.resources.enter_context(BoardServer(("127.0.0.1", 0), Handler))
            server.board = self.boards[slot - 1]
            self.addresses[slot] = server.server_address
            thread = threading.Thread(target=server.serve_forever, kwargs={"poll_interval": 0.01}, daemon=True)
            thread.start()
            self.resources.callback(server.shutdown)
        link = OpenLoopLink(self.boards_path, ethernet=True,
                            address_for=lambda slot: self.addresses.get(slot, ("127.0.0.1", 0)))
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

    def test_six_independent_tcp_endpoints_schedule_common_time(self):
        link = self.start()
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
        started = [board.entered[0] for board in self.boards if board.entered]
        self.assertEqual(len(started), 5)
        self.assertLessEqual(max(started) - min(started), 8)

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

    def test_disconnect_sends_stop_to_healthy_peers_without_restart(self):
        for board in self.boards:
            board.motion_time = 2
        link = self.start()
        self.until(link, lambda v: v["ready"])
        self.assertTrue(link.run(DEFAULT_ROWS, 2500))
        self.until(link, lambda v: v["state"] == "running")
        self.boards[0].unplugged = True
        result = self.until(link, lambda v: v["state"] == "fault")
        self.assertFalse(result["stop_confirmed"])
        self.assertEqual(sorted(set(self.writes(OpenCommand.STOP)) - {1}), [2, 3, 4, 5, 6])
        self.assertFalse(link.snapshot()["ready"])
        self.assertEqual(sorted(self.writes(OpenCommand.START_AT)), list(range(1, 7)))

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
