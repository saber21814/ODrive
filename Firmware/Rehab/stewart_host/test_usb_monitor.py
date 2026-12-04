import json
import tempfile
import unittest
from pathlib import Path

from fault_history import FaultHistory
from usb_monitor import UsbMonitor


SERIAL = "2065378F4247"
OTHER_SERIAL = "3392396C3335"
FAULT_ID = "0" * 32
TRACE_ID = "1" * 32


class InlineMonitor(UsbMonitor):
    def _loop(self):
        # Drive the supervisor deterministically without launching native USB.
        pass


class UsbMonitorTests(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory(dir=Path(__file__).resolve().parent)
        self.addCleanup(folder.cleanup)
        self.history = FaultHistory(folder.name)
        self.addCleanup(self.history.close)
        self.monitor = InlineMonitor(self.history)
        self.addCleanup(self.monitor.close)
        self.monitor._command("configure", dict(serial=SERIAL, repo=None))
        self.connect()

    def connect(self):
        self.monitor._receive(self.monitor.generation, dict(type="connected", serial=SERIAL,
                                                           static=dict(bandwidth=200)))

    def sample(self, stamp, amps=1.0, tick=None):
        self.monitor._receive(self.monitor.generation, dict(type="sample", serial=SERIAL, sample=dict(
            started_s=stamp, ended_s=stamp + 0.001, ia_a=amps, uptime_ms=tick)))

    def begin(self, key=TRACE_ID, stamp=10.0):
        self.monitor._command("begin", dict(key=key, begin_s=stamp, job_id=1, timestamp="2026-12-04T09:00:00+08:00",
                                            action="返回起点", direction="", transport="TCP", boards=(
            dict(serial=SERIAL, slot=2, command={"target_rad": 20}),
            dict(serial=OTHER_SERIAL, slot=4, command={"target_rad": -20}),
        )))

    def finish(self, key=TRACE_ID, stamp=11.0, state="complete", epoch=77):
        self.monitor._command("finish", dict(key=key, finish_s=stamp, result=state, batch=epoch, stop_confirmed=True,
                                             final_boards=(dict(serial=SERIAL, batch=epoch, travelled_rad=20),)))

    def test_fault_on_different_board_keeps_selected_usb_timeline(self):
        self.sample(8.5)
        self.sample(9.25)
        self.begin()
        self.sample(10.2, -2.1)
        self.monitor._command("fault", dict(key=TRACE_ID, fault_id=FAULT_ID, first_reported_slots=(4,),
                                           first_report_s=10.3))
        self.finish(state="fault")
        self.sample(11.2)
        self.sample(12.2)
        self.monitor._settle(13)
        directory = self.history.directory / "监测数据"
        meta = json.loads((directory / f"{FAULT_ID}.json").read_text(encoding="utf-8"))
        self.assertEqual((meta["serial"], meta["first_reported_slots"], meta["sample_count"]), (SERIAL, [4], 3))
        self.assertEqual((meta["first_sample_s"], meta["last_sample_s"]), (9.25, 11.2))
        self.assertEqual(self.monitor.peaks["ia_a"], 2.1)

    def test_disconnect_does_not_attach_reconnected_samples_to_old_batch(self):
        self.begin()
        self.sample(10.25)
        self.monitor._disconnect("Cable unplugged")
        self.connect()
        self.sample(10.5, 4)
        self.begin("2" * 32, 10.7)
        self.sample(10.9)
        old, new = (self.monitor.batch[key] for key in (TRACE_ID, "2" * 32))
        self.assertEqual([p["started_s"] for p in old["samples"]], [10.25])
        self.assertEqual([p["started_s"] for p in new["samples"]], [10.5, 10.9])
        self.assertEqual(old["metadata"]["usb_interruption"], "Cable unplugged")

    def test_successful_trace_can_be_exported_on_demand(self):
        self.begin()
        self.sample(10.1)
        self.finish()
        self.monitor._settle(13)
        self.assertFalse(self.history.records())
        self.monitor._publish()
        self.assertTrue(self.monitor.save_latest())
        action, values = self.monitor.commands.get_nowait()
        self.monitor._command(action, values)
        self.assertTrue(self.history.flush(2))
        event, = self.history.records()
        self.assertEqual((event["id"], event["kind"], event["rods"][0]["travelled_rad"]), (TRACE_ID, "monitor", 20))

    def test_previous_return_segment_cannot_be_saved_during_latest_tail(self):
        self.begin()
        self.sample(10.1)
        self.finish()
        latest_key = "2" * 32
        self.begin(latest_key, 11.1)
        self.sample(11.2)
        self.finish(latest_key, 12.2, epoch=78)
        self.monitor._settle(12.0)
        self.monitor._publish()
        self.assertFalse(self.monitor.save_latest())
        self.monitor._settle(13.3)
        self.assertEqual(self.monitor.last_success[0], latest_key)

    def test_disable_after_completion_preserves_manual_capture(self):
        self.begin()
        self.sample(10.1)
        self.finish()
        self.monitor._command("configure", dict(serial="", repo=None))
        self.monitor._settle(13)
        key, trace = self.monitor.last_success
        self.assertEqual((key, trace["metadata"]["serial"]), (TRACE_ID, SERIAL))
        self.assertEqual(trace["metadata"]["capture_status"], "partial")
