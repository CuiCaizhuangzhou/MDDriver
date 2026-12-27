"""Recorder, persistence and history export tests. No hardware required."""

import csv
import io
import sqlite3
import struct
import tempfile
import threading
import unittest
from contextlib import closing
from pathlib import Path
from unittest.mock import Mock

from mddriver.e350.history import Recorder, Store
from mddriver.e350.telemetry import ExceptionResponse

RESULT = struct.pack(">HHIHH", 4, 625, 65537, 913, 2)


class HistoryTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.db = Store(Path(self.tmp.name) / "events.db")
        self.monitor = Mock()
        self.monitor.lock = threading.RLock()
        self.rec = Recorder(self.db, self.monitor, lambda: ("/dev/ttyUSB0", ("127.0.0.1", 502), 8))

    def poll(self, *responses):
        self.monitor.read.side_effect = [x.to_bytes(4, "big") if isinstance(x, int) else x for x in responses]
        self.rec.poll(1)

    def test_baseline_identical_results_and_reopen(self):
        self.poll(5)
        self.poll(5)
        self.assertEqual(self.db.query("")["total"], 0)
        self.poll(6, RESULT, 6)
        self.poll(6)
        self.poll(7, RESULT, 7)
        self.rec.store = Store(self.db.path)
        self.poll(7)
        rows = self.db.query("")["rows"]
        self.assertEqual([r["counter"] for r in rows], [7, 6])
        self.assertEqual([rows[0][k] for k in ("torque", "angle", "elapsed", "result")], [0.625, 6553.7, 913, "滑牙"])
        self.assertEqual(self.monitor.read.call_args.args[3:], (0x20D7, 2))

    def test_direct_completions_rebaseline_only_their_station_even_after_restart(self):
        device = "/dev/ttyUSB0"
        self.poll(10)
        self.db.commit(device, 2, 35, 0)
        self.db.record_completion(device, 1, 1000, RESULT, 500)
        self.db.record_completion(device, 1, 2000, RESULT, 500)
        self.assertEqual(self.db.previous(device, 2), 35)
        self.rec.store = Store(self.db.path)
        self.poll(12)
        self.poll(12)
        result = self.db.query("")
        self.assertEqual((result["total"], result["missed"]), (2, 0))
        self.assertEqual([r["stamp"] for r in result["rows"]], [2000, 1000])
        self.assertTrue(all(r["counter"] is None for r in result["rows"]))
        raw = b"".join(self.db.query("", True)).decode("utf-8-sig")
        self.assertEqual([row[7] for row in list(csv.reader(io.StringIO(raw)))[1:]], ["", ""])
        self.poll(13, RESULT, 13)
        result = self.db.query("")
        self.assertEqual((result["total"], result["rows"][0]["counter"]), (3, 13))

    def test_targets_survive_reopen_and_csv_keeps_raw_driver_code(self):
        for n, (torque, target, code) in enumerate(
            [(69, 1400, 0), (128, 1400, 0), (1400, 1400, 0), (1400, 1401, 0), (1402, 1400, 0), (1402, 1400, 2)], 1
        ):
            self.db.record_completion("tool", 1, n, struct.pack(">HHIHH", 0, torque, 600, 100, code), target)
        saved = Store(self.db.path)
        data = saved.query("")
        self.assertEqual((data["total"], data["ok"]), (6, 2))
        self.assertEqual(
            [r["result"] for r in data["rows"]], ["滑牙", "正常", "扭矩不足", "正常", "扭矩不足", "扭矩不足"]
        )
        self.assertEqual([r["ok"] for r in data["rows"]], [False, True, False, True, False, False])
        self.assertEqual(saved.query("start=1&end=3")["ok"], 0)
        rows = list(csv.reader(io.StringIO(b"".join(saved.query("", True)).decode("utf-8-sig"))))
        self.assertEqual(rows[-1][6], "扭矩不足")
        self.assertEqual(rows[-1][-2:], ["1.400", "0"])

    def test_legacy_rows_without_targets_are_preserved_but_not_certified(self):
        path = Path(self.tmp.name) / "old.sqlite3"
        with closing(sqlite3.connect(path)) as db, db:
            db.execute("""CREATE TABLE records(id INTEGER PRIMARY KEY, stamp, unit, device, counter,
                          number, torque, angle, elapsed, code, gap)""")
            db.execute("INSERT INTO records VALUES (1,1000,1,'tool',-1,0,69,100002,3190,0,0)")
        saved = Store(path)
        saved.record_completion("tool", 1, 2000, struct.pack(">HHIHH", 0, 1400, 900, 300, 0), 1400)
        data = Store(path).query("")
        self.assertEqual((data["total"], data["ok"]), (2, 1))
        old = data["rows"][-1]
        self.assertEqual((old["id"], old["torque"], old["code"], old["result"]), (1, 0.069, 0, "目标待核对"))
        self.assertIsNone(old["target_torque"])

    def test_external_results_use_the_result_slot_target_or_remain_unverified(self):
        payload = struct.pack(">HHIHH", 4, 625, 65537, 913, 0)
        self.poll(1)
        self.poll(2, payload, struct.pack(">H", 626), 2)
        self.assertEqual(self.monitor.read.call_args_list[-2].args[3:], (0xE12C + 400, 1))
        self.poll(3, payload, struct.pack(">H", 625), 3)
        self.poll(4, payload, ExceptionResponse("unsupported"), 4)
        data = self.db.query("")
        self.assertEqual((data["total"], data["ok"]), (3, 1))
        self.assertEqual([r["result"] for r in data["rows"]], ["目标待核对", "正常", "扭矩不足"])

    def test_race_timeout_reset_gap_and_wrap(self):
        self.poll(12)
        self.poll(13, RESULT, 14)
        with self.assertRaises(OSError):
            self.poll(14, OSError())
        self.assertEqual(self.db.query("")["total"], 0)
        self.poll(14, RESULT, 14)
        self.poll(0)
        self.assertEqual(self.db.query("")["missed"], 1)
        self.assertEqual(self.db.query("")["total"], 1)
        self.db.commit("other", 2, 0xFFFFFFFF, 10)
        self.db.commit("other", 2, 0, 11, RESULT)
        self.assertEqual(self.db.query("unit=2")["missed"], 0)
        self.assertEqual(self.db.query("unit=2")["total"], 1)

    def test_units_time_snapshot_csv(self):
        self.rec.configure([2, 1, 2])
        self.assertEqual(self.db.units(), [1, 2])
        for bad in ([], [0], [128], [True], "1"):
            with self.assertRaises(ValueError):
                self.rec.configure(bad)
        for unit in (1, 2):
            for n in range(26):
                self.db.commit("test", unit, n, 1000 * n, RESULT)
        query = "start=2000&end=22000&unit=2&tz=480"
        data = self.db.query(query)
        self.assertEqual(data["total"], 20)
        self.assertEqual(len(data["rows"]), 12)
        query += f"&until={data['until']}"
        self.db.commit("test", 2, 26, 2001, RESULT)
        self.assertEqual(len(self.db.query(query + "&page=2")["rows"]), 8)
        raw = b"".join(self.db.query(query, True))
        rows = list(csv.reader(io.StringIO(raw.decode("utf-8-sig"))))
        self.assertEqual(len(rows), 21)
        self.assertEqual(rows[1][:7], ["1970-01-01 08:00:21.000", "2", "4", "0.625", "6553.7", "913", "滑牙"])
        self.assertEqual(rows[-1][0], "1970-01-01 08:00:02.000")
        for bad in ("start=100&end=99", "unit=128", "page=0"):
            with self.assertRaises(ValueError):
                self.db.query(bad)


if __name__ == "__main__":
    unittest.main()
