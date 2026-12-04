import csv
import json
from pathlib import Path
import tempfile
import unittest
from zipfile import ZipFile

from fault_history import FaultHistory, classify_faults, rod_reason, write_monitor_trace


def incident(event_id, timestamp="2026-12-02T17:05:10+08:00", *, stop_confirmed=True):
    rods = [{"slot": 1, "serial": "2064378F4247", "role": "first_reported", "travelled_rad": 25.0,
             "command": {"distance_rad": 40.0, "current_a": 1.0}, "faults": {"platform": 0x800}}]
    rods.extend({"slot": slot, "role": "group_stopped"} for slot in range(2, 7))
    return {
        "id": event_id, "timestamp": timestamp, "kind": "group", "transport": "TCP", "action": "Y 平移",
        "direction": "反向", "batch": 3681348167, "reason": "运行故障", "stop_confirmed": stop_confirmed,
        "rods": rods,
    }


class FaultDecoderTests(unittest.TestCase):
    def test_same_bit_in_system_and_platform_is_distinct(self):
        self.assertIn("母线回生过流", classify_faults({"system": 8})[0])
        self.assertIn("心跳中断", classify_faults({"platform": "0x8"})[0])

    def test_generic_wrapper_defers_to_system_root_cause(self):
        reasons = classify_faults({"system": 8, "axis": 0x40, "motor": 0x1000000, "platform": 0x800})
        self.assertEqual(len(reasons), 1)
        self.assertIn("母线回生过流", reasons[0])
        self.assertIn("具体原因未确认", classify_faults({"platform": 0x800})[0])

    def test_group_stop_and_driver_history_cannot_be_misread_as_roots(self):
        rod = {"role": "group_stopped", "faults": {"system": 8}}
        self.assertEqual(rod_reason(rod), "随组停止")
        self.assertFalse(classify_faults({"driver": 0x10}))
        labels = classify_faults({"motor": 8, "driver": 0x10})
        self.assertTrue(any("门极驱动故障" in item for item in labels))
        self.assertTrue(any("A 相下桥过流" in item for item in labels))
        self.assertTrue(any("故障位全为 1" in item for item in classify_faults({"motor": 8, "driver": 0x8007FF})))

    def test_extended_and_unknown_masks_are_preserved(self):
        self.assertIn("三相不平衡", classify_faults({"motor": 0x800000000})[0])
        self.assertIn("0x1000", classify_faults({"platform": 0x1800})[0])


class FaultHistoryTests(unittest.TestCase):
    def setUp(self):
        workspace = tempfile.TemporaryDirectory()
        self.addCleanup(workspace.cleanup)
        self.root = Path(workspace.name)
        self.history = FaultHistory(self.root / "故障记录")
        self.addCleanup(self.history.close)

    def test_records_survive_reopen_without_overwriting_other_runs(self):
        first = incident("one")
        self.assertTrue(self.history.submit(first))
        first["rods"][0]["travelled_rad"] = 999.0
        self.history.submit(incident("two", "2026-12-03T08:03:00+08:00"))
        self.history.close()
        reopened = FaultHistory(self.history.directory)
        self.addCleanup(reopened.close)
        records = reopened.records()
        self.assertEqual([event["id"] for event in records], ["two", "one"])
        self.assertEqual(records[1]["rods"][0]["travelled_rad"], 25.0)

    def test_same_id_is_enriched_and_nonfinite_fields_become_missing(self):
        data = incident("one", stop_confirmed=False)
        self.history.submit(data)
        self.assertTrue(self.history.flush(timeout=2))
        self.assertFalse(self.history.records()[0]["stop_confirmed"])
        data["stop_confirmed"] = True
        data["rods"][0]["faults"]["system"] = 8
        data["rods"][0]["details"] = {"readback": {"IBUS": float("nan")}}
        self.history.submit(data)
        self.assertTrue(self.history.flush(timeout=2))
        only, = self.history.records()
        self.assertTrue(only["stop_confirmed"])
        self.assertIsNone(only["rods"][0]["details"]["readback"]["IBUS"])
        self.assertIn("母线回生过流", rod_reason(only["rods"][0]))

    def test_date_filtered_zip_includes_bom_raw_and_individual_rod_roles(self):
        data = incident("one", stop_confirmed=False)
        data["rods"][0]["faults"].update(system=8, motor=0x1000000)
        data["rods"][0]["stop_confirmed"] = True
        data["rods"][5].update(role="stop_unconfirmed", stop_confirmed=False)
        self.history.submit(data)
        self.history.submit(incident("next", "2026-12-03T00:00:00+08:00"))
        self.assertTrue(self.history.flush(timeout=2))
        destination = self.root / "故障包.zip"
        self.assertEqual(self.history.export(destination, "2026-12-02", "2026-12-02"), 1)
        with ZipFile(destination) as archive:
            summary = archive.read("故障汇总.csv")
            self.assertTrue(summary.startswith(b"\xEF\xBB\xBF"))
            rows = list(csv.DictReader(summary.decode("utf-8-sig").splitlines()))
            self.assertEqual(len(rows), 6)
            self.assertIn("母线回生过流", rows[0]["诊断"])
            self.assertEqual(rows[0]["系统故障码"], "0x8")
            self.assertEqual(rows[0]["停机状态"], "已确认停止")
            self.assertEqual(rows[1]["通道结果"], "随组停止")
            self.assertEqual(rows[5]["停机状态"], "停止未确认")
            self.assertNotIn("原始记录/next.json", archive.namelist())
            self.assertEqual(json.loads(archive.read("原始记录/one.json"))["rods"][0]["faults"]["system"], 8)

    def test_export_matches_usb_monitor_trace_by_record_and_preserves_time_and_extra_fields(self):
        self.history.submit(incident("one"))
        self.history.submit(incident("other-date", "2026-12-03T00:00:00+08:00"))
        self.assertTrue(self.history.flush(timeout=2))
        trace = {"metadata": {"serial": "2065378F4247", "begin_s": 42.0, "batch": 3681348167},
                 "samples": [{"started_s": 41.97, "ended_s": 41.99, "ia_a": 5.25,
                              "driver_error": 8, "extra": {"quality": "valid"}},
                             {"started_s": 42.17, "axis_state": 1, "ia_a": float("nan")}]}
        for record_id in ("one", "other-date", "orphan"):
            write_monitor_trace(self.history.directory, record_id, trace)
        destination = self.root / "故障包.zip"
        self.assertEqual(self.history.export(destination, "2026-12-02", "2026-12-02"), 1)
        with ZipFile(destination) as archive:
            self.assertEqual(set(archive.namelist()), {"故障汇总.csv", "原始记录/one.json",
                                                       "监测数据/one.csv", "监测数据/one.json"})
            details = json.loads(archive.read("监测数据/one.json"))
            self.assertEqual(details["record_id"], "one")
            self.assertEqual(details["serial"], "2065378F4247")
            self.assertEqual(details["sample_count"], 2)
            original = json.loads(archive.read("原始记录/one.json"))
            self.assertEqual(original["rods"][0]["serial"], "2064378F4247")
            raw_csv = archive.read("监测数据/one.csv")
            self.assertTrue(raw_csv.startswith(b"\xEF\xBB\xBF"))
            first, last = csv.DictReader(raw_csv.decode("utf-8-sig").splitlines())
            self.assertEqual(first["elapsed_s"], "-0.03")
            self.assertEqual(first["started_s"], "41.97")
            self.assertEqual(first["ia_a"], "5.25")
            self.assertEqual(json.loads(first["extra"]), {"quality": "valid"})
            self.assertEqual(last["ia_a"], "")

    def test_partial_monitor_exports_keep_original_record_without_uncommitted_data(self):
        self.history.submit(incident("missing"))
        self.history.submit(incident("corrupt"))
        self.assertTrue(self.history.flush(timeout=2))
        trace = {"metadata": {}, "samples": []}
        for record_id in ("missing", "corrupt"):
            write_monitor_trace(self.history.directory, record_id, trace)
        monitor_dir = self.history.directory / "监测数据"
        (monitor_dir / "missing.json").unlink()
        (monitor_dir / "corrupt.csv").write_bytes(b"partial replacement")
        destination = self.root / "故障包.zip"
        self.assertEqual(self.history.export(destination), 2)
        with ZipFile(destination) as archive:
            self.assertEqual(set(archive.namelist()), {"故障汇总.csv", "原始记录/missing.json", "原始记录/corrupt.json"})

    def test_monitor_reference_record_is_exportable_as_a_nonfault_comparison(self):
        event = incident("reference")
        event.update(kind="monitor", reason="正常动作监测对照", rods=[{"slot": 2, "role": "participant"}])
        self.history.submit(event)
        self.assertTrue(self.history.flush(timeout=2))
        write_monitor_trace(self.history.directory, "reference", {"metadata": {}, "samples": []})
        destination = self.root / "监测.zip"
        self.assertEqual(self.history.export(destination), 1)
        with ZipFile(destination) as archive:
            entry, = csv.DictReader(archive.read("故障汇总.csv").decode("utf-8-sig").splitlines())
            self.assertEqual(entry["试验"], "监测对照")
            self.assertEqual(entry["通道结果"], "参与通道")
            self.assertEqual(entry["电机故障码"], "")
            self.assertIn("监测数据/reference.csv", archive.namelist())

    def test_empty_or_invalid_filter_does_not_replace_previous_export(self):
        destination = self.root / "existing.zip"
        destination.write_bytes(b"existing")
        self.assertEqual(self.history.export(destination, "2026-12-02"), 0)
        with self.assertRaisesRegex(ValueError, "起始日期"):
            self.history.records("2026-12-03", "2026-12-02")
        self.assertEqual(destination.read_bytes(), b"existing")

    def test_corrupt_record_is_counted_without_hiding_valid_records(self):
        self.history.submit(incident("valid"))
        self.assertTrue(self.history.flush(timeout=2))
        (self.history.directory / "corrupt.json").write_text("{", encoding="utf-8")
        self.assertEqual([event["id"] for event in self.history.records()], ["valid"])
        self.assertEqual(self.history.load_errors, 1)

    def test_disk_failure_is_reported_without_crashing_sender(self):
        self.history.directory.write_text("not a folder", encoding="utf-8")
        self.assertTrue(self.history.submit(incident("id")))
        self.assertTrue(self.history.flush(timeout=2))
        self.assertIn("故障记录未保存", self.history.error)

    def test_invalid_id_is_not_used_as_a_path(self):
        self.assertFalse(self.history.submit(incident("../bad")))
        self.assertIn("记录编号无效", self.history.error)
