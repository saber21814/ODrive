import contextlib
import json
from pathlib import Path
import socketserver
import tempfile
import threading
import time
import unittest
import zlib

from platform_link import (CAL_FIELDS, EPOCH, ENABLE, PREPARE, RELEASE, SETPOINT,
                           SETPOINT_BODY, STATUS, STATUS_BODY, STOP, GroupLink, clock_ms)
from rh_transport import HEADER, HELLO_REPLY, IDENTITY, WORD


class Server(socketserver.ThreadingTCPServer):
    daemon_threads = True


class Handler(socketserver.StreamRequestHandler):
    def handle(self):
        board = self.server
        while True:
            header = self.rfile.read(HEADER.size)
            if not header:
                return
            _, _, _, length, command, session, sequence = HEADER.unpack(header)
            body = self.rfile.read(length)
            checksum, = WORD.unpack(self.rfile.read(4))
            if checksum != zlib.crc32(header + body) or board.drop:
                return
            data = b""
            if command == 1:
                session = 42
                data = HELLO_REPLY.pack(1, 256, 0x1201)
            elif command == 27:
                data = IDENTITY.pack(board.slot, board.slot)
            elif command == STATUS:
                if board.pending and not board.no_apply:
                    frame, stamp = board.pending
                    if ((clock_ms(time.monotonic()) - stamp) & 0xFFFFFFFF) < 0x80000000:
                        board.frame = frame
                        board.pending = None
                flags = 12 | (2 if board.phase == 2 else 16) | bool(board.epoch)
                data = STATUS_BODY.pack(1, clock_ms(time.monotonic()), board.phase,
                                        board.epoch, board.frame, flags, 0, 275.0, 0.0)
            elif command == PREPARE:
                board.epoch, = EPOCH.unpack_from(body)
                board.phase = 1
            elif command == ENABLE:
                board.phase = 2
            elif command == SETPOINT:
                _, frame, execute, length, speed = SETPOINT_BODY.unpack(body)
                board.pending = (frame, execute)
                board.setpoints.append((execute, length, speed))
            elif command == STOP:
                board.stops += 1
                board.phase = 3
            elif command == RELEASE:
                board.epoch = board.phase = 0
            packet = HEADER.pack(b"RH", 1, 1, len(data) + 4, command, session, sequence) + WORD.pack(0) + data
            self.wfile.write(packet + WORD.pack(zlib.crc32(packet)))


class GroupTests(unittest.TestCase):
    def setUp(self):
        self.stack = contextlib.ExitStack()
        self.addCleanup(self.stack.close)
        tmp = Path(self.stack.enter_context(tempfile.TemporaryDirectory()))
        self.boards = tmp / "boards.json"
        self.cal = tmp / "cal.json"
        rows = [{"slot": slot, "serial": f"{slot:012X}"} for slot in range(1, 7)]
        self.boards.write_text(json.dumps({"boards": rows}), encoding="utf-8")
        self.cal.write_text(json.dumps({
            "commissioned": True, "stop_and_hold_verified": True,
            "following_error_mm": 1.5, "following_error_s": 0.08,
            "actuators": [{**row, "verified": True, **dict(zip(
                CAL_FIELDS, [275, 0, 2, 200, 350, 30, 100]))} for row in rows],
        }), encoding="utf-8")
        self.servers = []
        for slot in range(1, 7):
            server = self.stack.enter_context(Server(("127.0.0.1", 0), Handler))
            server.slot = slot
            server.drop = False
            server.no_apply = False
            server.pending = None
            server.phase = server.epoch = server.frame = server.stops = 0
            server.setpoints = []
            threading.Thread(target=server.serve_forever, kwargs={"poll_interval": 0.01},
                             daemon=True).start()
            self.stack.callback(server.shutdown)
            self.servers.append(server)

    def link(self, calibration=None):
        group = GroupLink(self.boards, calibration or self.cal,
                          address_for=lambda slot: self.servers[slot - 1].server_address)
        group.start()
        def close():
            group.close()
            group.thread.join(1.5)
        self.stack.callback(close)
        return group

    def wait_for(self, predicate, tick=None):
        deadline = time.monotonic() + 2
        while time.monotonic() < deadline:
            if predicate():
                return
            if tick:
                tick()
            time.sleep(0.008)
        self.fail("群组联调超时")

    def test_uncalibrated_is_read_only(self):
        group = self.link(self.cal.with_name("unset.json"))
        self.wait_for(lambda: all(row["connected"] for row in group.snapshot()["boards"]))
        self.assertFalse(group.enable())
        self.assertEqual([server.phase for server in self.servers], [0] * 6)

    def test_six_timed_targets_then_stop(self):
        group = self.link()
        self.wait_for(lambda: group.snapshot()["ready"])
        self.assertTrue(group.enable())
        self.wait_for(lambda: group.snapshot()["state"] == "running")
        self.wait_for(lambda: all(any(point[1] == 276 for point in server.setpoints)
                                  for server in self.servers),
                      lambda: group.set_lengths([276] * 6))
        stamps = [next(point[0] for point in server.setpoints if point[1] == 276)
                  for server in self.servers]
        self.assertLessEqual(max(stamps) - min(stamps), 8)
        group.stop()
        self.wait_for(lambda: group.snapshot()["state"] == "idle")
        self.assertTrue(all(server.stops == 1 and server.epoch == 0 for server in self.servers))

    def test_one_link_lost_stops_peers(self):
        group = self.link()
        self.wait_for(lambda: group.snapshot()["ready"])
        self.assertTrue(group.enable())
        self.wait_for(lambda: group.snapshot()["state"] == "running")
        self.servers[1].drop = True
        self.wait_for(lambda: all(server.stops for n, server in enumerate(self.servers) if n != 1),
                      lambda: group.set_lengths([275] * 6))
        self.wait_for(lambda: group.snapshot()["state"] == "fault")

    def test_acknowledged_but_unapplied_frame_stops(self):
        group = self.link()
        self.wait_for(lambda: group.snapshot()["ready"])
        self.servers[1].no_apply = True
        self.assertTrue(group.enable())
        self.wait_for(lambda: group.snapshot()["state"] == "running")
        self.wait_for(lambda: group.snapshot()["state"] == "fault",
                      lambda: group.set_lengths([275] * 6))
        self.assertIn("执行帧未确认", group.snapshot()["reason"])

    def test_fresh_but_stuck_feedback_stops(self):
        group = self.link()
        self.wait_for(lambda: group.snapshot()["ready"])
        self.assertTrue(group.enable())
        self.wait_for(lambda: group.snapshot()["state"] == "running")
        self.wait_for(lambda: group.snapshot()["state"] == "fault",
                      lambda: group.set_lengths([278] * 6))
        self.assertIn("杆长跟踪超差", group.snapshot()["reason"])


if __name__ == "__main__":
    unittest.main()
