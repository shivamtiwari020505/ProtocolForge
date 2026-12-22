"""End-to-end checks for the bounded RTL sweep and exported measurements."""
import csv
import json
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory
import unittest


class ResponseTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        root = Path(__file__).resolve().parents[1]
        with TemporaryDirectory() as temp:
            subprocess.run([sys.executable, "tools/characterize.py", "--quick", "--jobs", "2",
                            "--output", temp], cwd=root, check=True)
            out = Path(temp)
            cls.summary = json.loads((out / "summary.json").read_text(encoding="utf-8"))
            with (out / "trials.csv").open(encoding="utf-8", newline="") as stream:
                cls.rows = list(csv.DictReader(stream))
            cls.html = (out / "report.html").read_text(encoding="utf-8")

    def test_paired_trials(self):
        self.assertEqual(self.summary["source"], "rtl")
        self.assertTrue(self.summary["quick"])
        self.assertEqual(len(self.rows), self.summary["trials"])
        self.assertEqual(len(self.rows), 122)
        self.assertNotIn("__DATA__", self.html)
        self.assertEqual({r["marker_cycles"] for r in self.rows}, {"240"})
        for trial in range(61):
            a, b = [r for r in self.rows if int(r["trial"]) == trial]
            self.assertEqual((a["method"], b["method"]), ("checker", "polling"))
            for field in ("scenario", "retry_age", "pulse_width", "pulse_age", "address"):
                self.assertEqual(a[field], b[field])

    def test_window_and_expiry(self):
        for name, stats in self.summary["methods"].items():
            rows = {int(r["retry_age"]): r for r in self.rows
                    if r["method"] == name and r["scenario"] == "retry"}
            self.assertEqual(stats["correct"], 21)
            self.assertEqual(stats["error_cycles"]["count"], 20)
            self.assertEqual([rows[t]["observed"] for t in (199, 200, 800, 801, 1200, 1201)],
                             ["EARLY", "PASS", "PASS", "LATE", "LATE", "MISS"])
            self.assertEqual(rows[1201]["observed_age"], "")
            self.assertEqual(rows[1201]["error_cycles"], "")
            self.assertEqual(stats["ack_delay_cycles"]["histogram"], {"3409": 11})
            self.assertEqual(stats["recoveries"], 2)

    def test_later_retry_does_not_count_as_a_pulse_hit(self):
        hw, sw = (self.summary["methods"][k] for k in ("checker", "polling"))
        self.assertEqual(hw["missed_pulses"], 0)
        self.assertEqual(hw["error_cycles"]["maximum"], 0)
        self.assertEqual(sw["error_cycles"]["maximum"], 5)
        self.assertEqual(sw["pulse_misses_by_width"], {"1": 5, "2": 3, "3": 1, "4": 0, "8": 0})
        self.assertEqual(sw["blind_phase_ranges"]["3"], [[1, 1]])
        missed = [r for r in self.rows if r["missed_first"] == "1"]
        self.assertEqual(len(missed), 9)
        for r in missed:
            self.assertEqual((r["observed"], r["ack"], r["correct"], r["error_cycles"]),
                             ("PASS", "1", "0", ""))


if __name__ == "__main__":
    unittest.main()
