import json
from pathlib import Path
import tempfile
import time
from types import SimpleNamespace
import unittest
import zlib

from platform_link import CAL_FIELDS, CALIBRATION_BODY, EPOCH, SETPOINT_BODY, STATUS_BODY, clock_ms
from rh_transport import Command, HEADER, HELLO_REPLY, IDENTITY, WORD
from usb_link import DIAGNOSTICS, ODRIVE_USB_ID, UsbGroupLink


class BoardModel:
    def __init__(self, slot, *, legacy=False):
        self.identity = slot
        self.legacy = legacy
        self.offset_ms = 1000 * slot
        self.delay = slot * 0.00005
        self.phase = self.epoch = self.frame = 0
        self.length = 275.0
        self.timed = []
        self.stop_at = None
        self.pending = None
        self.applied_time = 0
        self.applied_velocity = 0.0
        self.silent_setpoint = self.offline = False
        self.commands = []

    def reply(self, command, payload):
        self.commands.append(command)
        now = (clock_ms(time.monotonic()) + self.offset_ms) & 0xFFFFFFFF
        result, response = 0, b""
        if command == Command.HELLO:
            response = HELLO_REPLY.pack(1, 256, 0x1201)
        elif command == Command.GET_IDENTITY:
            response = IDENTITY.pack(0, self.identity)
        elif command == Command.DIAGNOSTICS:
            words = [0] * 63
            words[11] = 6
            response = DIAGNOSTICS.pack(*words)
        elif self.legacy:
            result = 6
        elif command == Command.PLATFORM_STATUS:
            if self.pending and (now - self.pending[1]) & 0xFFFFFFFF < 0x80000000:
                self.frame, self.applied_time, self.length, self.applied_velocity = self.pending
                self.pending = None
            flags = 12 | (1 if self.epoch else 0) | (2 if self.phase == 2 else 16)
            response = STATUS_BODY.pack(1, now, self.phase, self.epoch, self.frame, flags, 0, self.length, 0)
        elif command == Command.PLATFORM_PREPARE:
            self.epoch = CALIBRATION_BODY.unpack(payload)[0]
            self.phase = 1
        elif command == Command.PLATFORM_ENABLE:
            self.phase = 2
            self.applied_time = now
        elif command == Command.PLATFORM_SETPOINT:
            if self.silent_setpoint:
                self.offline = True
                return None
            epoch, frame, scheduled, position, speed = SETPOINT_BODY.unpack(payload)
            delta = (scheduled - self.applied_time) & 0xFFFFFFFF
            lead = (scheduled - now) & 0xFFFFFFFF
            if epoch != self.epoch or not (0 < lead <= 100 and 0 < delta <= 200) or self.pending:
                return WORD.pack(7)
            if abs(position - self.length) > 30 * delta / 1000 + 0.0001 or abs(speed - self.applied_velocity) > 0.1 * delta + 0.0001:
                return WORD.pack(2)
            self.pending = (frame, scheduled, position, speed)
            self.timed.append((frame, (scheduled - self.offset_ms) & 0xFFFFFFFF, position))
        elif command == Command.PLATFORM_STOP:
            self.stop_at = clock_ms(time.monotonic())
            self.phase = 3
            self.pending = None
        elif command == Command.PLATFORM_RELEASE:
            assert EPOCH.unpack(payload)[0] == self.epoch
            self.phase = self.epoch = 0
        else:
            raise AssertionError(f"Unexpected USB command {command}")
        return WORD.pack(result) + response


class SerialPort:
    def __init__(self, port, board, timeout):
        self.port, self.board, self.timeout = port, board, timeout
        self.pending = bytearray()
        self.delayed = False
        self.closed = False

    def reset_input_buffer(self):
        self.pending.clear()

    def write(self, packet):
        _, _, _, size, command, session, sequence = HEADER.unpack_from(packet)
        if not self.board.offline:
            payload = self.board.reply(command, packet[HEADER.size:HEADER.size + size])
            if payload is not None:
                if command == Command.HELLO:
                    session = 42
                frame = HEADER.pack(b"RH", 1, 1, len(payload), command, session, sequence) + payload
                self.pending.extend(frame + WORD.pack(zlib.crc32(frame)))
                self.delayed = True
        return len(packet)

    def read(self, size):
        if not self.pending:
            time.sleep(0.050 if self.board.offline else self.timeout)
            return b""
        if self.delayed:
            # Keep sub-millisecond skew independent of Windows timer rounding.
            until = time.perf_counter() + self.board.delay
            while time.perf_counter() < until:
                pass
            self.delayed = False
        chunk = self.pending[:min(size, 11)]
        del self.pending[:len(chunk)]
        return chunk

    def close(self):
        self.closed = True


def port(device, serial, vid_pid=ODRIVE_USB_ID):
    return SimpleNamespace(device=device, serial_number=f"{serial:012X}", vid=vid_pid[0], pid=vid_pid[1])


class UsbGroupTests(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.boards = Path(temp.name) / "boards.json"
        self.calibration = Path(temp.name) / "calibration.json"
        self.devices = {f"COM{slot}": BoardModel(slot) for slot in range(1, 7)}
        self.discovered = [port(f"COM{slot}", slot) for slot in range(1, 7)]
        self.streams = []
        self.register(6)

    def register(self, count):
        rows = [{"slot": slot, "serial": f"{slot:012X}" if slot <= count else ""} for slot in range(1, 7)]
        self.boards.write_text(json.dumps({"boards": rows}), encoding="utf-8")
        self.calibration.write_text(json.dumps({
            "commissioned": True, "stop_and_hold_verified": True, "following_error_mm": 1.5,
            "following_error_s": 0.08, "actuators": [
                {**row, "verified": True, **dict(zip(CAL_FIELDS, [275, 0, 2, 200, 350, 30, 100]))}
                for row in rows
            ],
        }), encoding="utf-8")

    def open_port(self, *, port, timeout, **kwargs):
        stream = SerialPort(port, self.devices[port], timeout)
        self.streams.append(stream)
        return stream

    def link(self):
        group = UsbGroupLink(self.boards, self.calibration,
                             drivers=lambda: (self.open_port, lambda: tuple(self.discovered)))
        group.start()

        def close():
            group.close()
            group.thread.join(1.5)
            group.directory.thread.join(0.6)
            self.assertFalse(group.thread.is_alive())
            self.assertTrue(all(stream.closed for stream in self.streams))

        self.addCleanup(close)
        return group

    def wait_for(self, group, predicate, tick=None):
        deadline = time.monotonic() + 3
        while time.monotonic() < deadline:
            sample = group.snapshot()
            if predicate(sample):
                return sample
            if tick:
                tick()
            time.sleep(0.008)
        self.fail(group.snapshot())

    def arm(self, group):
        self.wait_for(group, lambda sample: sample["ready"])
        self.assertTrue(group.enable())
        self.wait_for(group, lambda sample: sample["state"] == "running")

    def test_legacy_identity_mismatch_and_usb_renumbering(self):
        self.register(2)
        self.devices["COM1"].legacy = True
        self.devices["COM2"].identity = 99
        self.discovered.append(port("COM15", 15, (1, 2)))
        group = self.link()
        sample = self.wait_for(group, lambda sample: sample["boards"][0]["connected"] and
                               "000000000063" in sample["boards"][1]["fault"])
        self.assertIn("更新 USB", sample["boards"][0]["fault"])
        self.assertIn("dev0 · COM1", sample["boards"][0]["transport_detail"])
        self.assertEqual(sample["unregistered"], tuple(f"{slot:012X}" for slot in range(3, 7)))
        self.assertFalse(group.enable())
        self.devices["COM1"].offline = True
        self.discovered.pop(0)
        self.wait_for(group, lambda sample: not sample["boards"][0]["connected"])
        self.devices["COM21"] = BoardModel(1, legacy=True)
        self.discovered.append(port("COM21", 1))
        self.wait_for(group, lambda sample: "COM21" in sample["boards"][0].get("transport_detail", ""))
        self.assertTrue(all(command in (1, 18, 27, 33) for command in self.devices["COM21"].commands))

    def test_synchronized_nonzero_lift_and_tilt_with_shifted_board_clocks(self):
        group = self.link()
        self.arm(group)
        boards = list(self.devices.values())

        def targets(lengths, speeds):
            self.wait_for(group, lambda s: all(row["length_mm"] == length
                                                for row, length in zip(s["boards"], lengths)),
                          lambda: group.set_lengths(lengths, speeds))

        targets([275.125] * 6, [1.5] * 6)
        tilt = [275.25] * 3 + [275.0625] * 3
        targets(tilt, [2.0] * 3 + [-0.5] * 3)
        frames = [next(point for point in board.timed if point[2] == length)
                  for board, length in zip(boards, tilt)]
        self.assertEqual(len({point[0] for point in frames}), 1)
        self.assertLessEqual(max(point[1] for point in frames) - min(point[1] for point in frames), 8)
        group.stop()
        self.wait_for(group, lambda s: s["state"] == "idle")
        self.assertTrue(all(board.stop_at is not None and board.epoch == 0 for board in boards))

    def test_silent_setpoint_stops_healthy_ports_before_execution(self):
        for board in self.devices.values():
            board.delay = 0
        group = self.link()
        self.arm(group)
        self.devices["COM2"].silent_setpoint = True
        sample = self.wait_for(group, lambda s: s["state"] == "fault")
        self.assertIn("六路发送失败", sample["reason"])
        self.assertIn("停止未确认", sample["reason"])
        for port_name, board in self.devices.items():
            if port_name != "COM2":
                self.assertIsNotNone(board.stop_at)
                self.assertLess(board.stop_at, board.timed[-1][1])
                self.assertLess(board.frame, board.timed[-1][0])


class UsbMotionTimingTests(unittest.TestCase):
    def test_lift_and_ten_edge_laps_with_usb_update_delay(self):
        from stewart_motion import Simulation

        class UsbSimulation(Simulation):
            control_dt = UsbGroupLink.period
            integration_dt = control_dt / round(control_dt / Simulation.integration_dt)

        lift = UsbSimulation(mode="lift")
        lift.plant.delay += UsbGroupLink.lead_ms / 1000
        self.assertEqual(lift.step(6)["status"], "complete")

        ball = UsbSimulation(mode="ball", ball_pattern="edge", ball_speed_m_s=0.060, visual_delay_s=0.060)
        ball.plant.delay += UsbGroupLink.lead_ms / 1000
        clearance = float("inf")
        for _ in range(850):
            sample = ball.step(0.20)
            self.assertEqual(sample["status"], "running", sample["message"])
            clearance = min(clearance, sample["edge_clearance_m"])
            if sample["laps"] >= 10:
                break
        self.assertEqual(sample["laps"], 10)
        self.assertGreater(clearance, 0.025)


if __name__ == "__main__":
    unittest.main()
