import json
import os
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

SCRIPT = Path(__file__).resolve().parents[1] / "tools/hold_audit.py"
HEADER = "elapsed_ms,cumulative_mm,persistent_creep,unpowered\n"


class HoldAuditTest(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)

    def run_cli(self, rows, recovery="600000", header=HEADER, raw=None, omit_recovery=False):
        path = Path(self.tmp.name) / "input.csv"
        path.write_text(
            raw if raw is not None else header + "".join(r + "\n" for r in rows), encoding="utf-8"
        )
        cmd = [sys.executable, str(SCRIPT), str(path)]
        if not omit_recovery:
            cmd += ["--recovery-ms", recovery]
        proc = subprocess.run(cmd, capture_output=True, text=True, timeout=10)
        self.assertEqual(proc.stderr, "")
        self.assertEqual(len(proc.stdout.strip().splitlines()), 1)
        return proc.returncode, json.loads(proc.stdout)

    def test_pass_at_default_threshold(self):
        code, out = self.run_cli(["0,0,0,1", "300000,1.25,0,1", "600000,2.0,0,1"], recovery="1000")
        self.assertEqual(code, 0)
        self.assertEqual(out["status"], "pass")
        self.assertEqual(out["duration_ms"], 600000)
        self.assertEqual(out["samples"], 3)
        self.assertEqual(out["cumulative_mm"], "2.0")
        self.assertEqual(out["reasons"], [])

    def test_recovery_raises_threshold(self):
        rows = ["0,0,0,1", "600000,0,0,1"]
        code, out = self.run_cli(rows, recovery="600001")
        self.assertEqual(code, 1)
        self.assertIn("600000 < required 600001", " ".join(out["reasons"]))
        code, out = self.run_cli(["0,0,0,1", "700000,0.5,0,1"], recovery="700000")
        self.assertEqual(code, 0)

    def test_short_duration_fails(self):
        code, out = self.run_cli(["0,0,0,1", "599999,0,0,1"])
        self.assertEqual(code, 1)
        self.assertEqual(out["status"], "fail")
        self.assertIn("duration_ms 599999 < required 600000", out["reasons"])

    def test_powered_sample_fails(self):
        code, out = self.run_cli(["0,0,0,1", "300000,0.5,0,0", "600000,0.5,0,1"])
        self.assertEqual(code, 1)
        self.assertIn("all samples must be unpowered", out["reasons"])

    def test_persistent_creep_fails(self):
        code, out = self.run_cli(["0,0,0,1", "300000,0.5,1,1", "600000,0.5,0,1"])
        self.assertEqual(code, 1)
        self.assertIn("persistent creep present", out["reasons"])

    def test_cumulative_over_two_mm_fails(self):
        code, out = self.run_cli(["0,0,0,1", "600000,2.01,0,1"])
        self.assertEqual(code, 1)
        self.assertIn("cumulative_mm 2.01 > 2", out["reasons"])

    def test_failure_reasons_collected(self):
        code, out = self.run_cli(["0,0,0,1", "100,2.5,1,0"])
        self.assertEqual(code, 1)
        self.assertEqual(len(out["reasons"]), 4)

    def test_decimal_formats_and_exact_boundary(self):
        for value in ["0", "0.000", "2", "2.000", "1.999999"]:
            code, _ = self.run_cli(["0,0,0,1", f"600000,{value},0,1"], recovery="1")
            self.assertEqual(code, 0, value)

    def test_invalid_inputs_exit_2(self):
        cases = [
            ("", True),
            (HEADER, True),
            ("time,cumulative_mm,persistent_creep,unpowered\n0,0,0,1\n", True),
            (HEADER + "0,0,0\n", True),
            (HEADER + "0,0,0,1,9\n", True),
            (HEADER + "0,0,0,1\n\n600000,0,0,1\n", True),
            (HEADER + "-1,0,0,1\n", True),
            (HEADER + "1,0,0,1\n600000,0,0,1\n", True),
            (HEADER + "0,0,0,1\n0,0,0,1\n", True),
            (HEADER + "0,0,0,1\n10,0,0,1\n9,0,0,1\n", True),
            (HEADER + "0,0.1,0,1\n600000,0.1,0,1\n", True),
            (HEADER + "0,0,0,1\n600000,1.5,0,1\n600001,1.4,0,1\n", True),
            (HEADER + "0,0,2,1\n600000,0,0,1\n", True),
            (HEADER + "0,0,0,2\n600000,0,0,1\n", True),
            (HEADER + "0,0,0,true\n600000,0,0,1\n", True),
            (HEADER + "0,0,0,1\n600000,-0.1,0,1\n", True),
            (HEADER + "0,0,0,1\n600000,NaN,0,1\n", True),
            (HEADER + "0,0,0,1\n600000,Infinity,0,1\n", True),
            (HEADER + "0,0,0,1\n600000,1e2,0,1\n", True),
            (HEADER + "0,0,0,1\n600000,1_0,0,1\n", True),
            (HEADER + "0,0,0,1\n600000, 1,0,1\n", True),
            (HEADER + "0,0,0,1\n600000.0,1,0,1\n", True),
            (HEADER + "0,0,0,1\n+600000,1,0,1\n", True),
        ]
        for raw, _ in cases:
            with self.subTest(raw=raw):
                code, out = self.run_cli([], raw=raw)
                self.assertEqual(code, 2)
                self.assertEqual(out["status"], "error")
                self.assertIn("error", out)

    def test_invalid_recovery_argument(self):
        for value in ["0", "-1", "1.5", "abc", "+5", "1_0", "", " 5"]:
            with self.subTest(value=value):
                code, out = self.run_cli(["0,0,0,1", "600000,0,0,1"], recovery=value)
                self.assertEqual(code, 2)
                self.assertEqual(out["status"], "error")

    def test_missing_recovery_argument(self):
        code, out = self.run_cli(["0,0,0,1", "600000,0,0,1"], omit_recovery=True)
        self.assertEqual(code, 2)
        self.assertEqual(out["status"], "error")

    def test_missing_file(self):
        proc = subprocess.run(
            [
                sys.executable,
                str(SCRIPT),
                os.path.join(self.tmp.name, "absent.csv"),
                "--recovery-ms",
                "1",
            ],
            capture_output=True,
            text=True,
            timeout=10,
        )
        self.assertEqual(proc.returncode, 2)
        self.assertEqual(proc.stderr, "")
        self.assertEqual(json.loads(proc.stdout)["status"], "error")


if __name__ == "__main__":
    unittest.main()
