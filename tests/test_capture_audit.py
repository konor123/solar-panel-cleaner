#!/usr/bin/env python3
import json
import os
import subprocess
import sys
import tempfile
import unittest

from tools import capture_audit

HEADER = ",".join(capture_audit.HEADER)


def rows(phase, n, miss=()):
    out = []
    for i in range(1, n + 1):
        err = "12.5" if i in miss else "-3.2"
        out.append(f"{phase},T{i},0,0,0.015,0,{err},1,1,0")
    return out


def csv_text(internal_miss=(), official_miss=(), extra=()):
    lines = [HEADER] + rows("internal", 20, internal_miss) + rows("official", 10, official_miss)
    lines += list(extra)
    return "\n".join(lines) + "\n"


class AuditTests(unittest.TestCase):
    def run_cli(self, text):
        with tempfile.NamedTemporaryFile("w", suffix=".csv", delete=False) as f:
            f.write(text)
            path = f.name
        try:
            p = subprocess.run(
                [sys.executable, capture_audit.__file__, path],
                capture_output=True,
                text=True,
            )
            return p.returncode, p.stdout
        finally:
            os.unlink(path)

    def test_pass_exact_thresholds(self):
        code, out = self.run_cli(csv_text(internal_miss=(7,)))
        self.assertEqual(code, 0)
        data = json.loads(out)
        self.assertEqual(data["status"], "pass")
        self.assertEqual(data["internal_captured"], 19)
        self.assertEqual(data["official_captured"], 10)
        self.assertEqual(data["unsafe_trials"], 0)

    def test_internal_below_19_fails(self):
        code, out = self.run_cli(csv_text(internal_miss=(1, 2)))
        self.assertEqual(code, 1)
        self.assertEqual(json.loads(out)["status"], "fail")

    def test_unsafe_trial_rejected_even_if_internal_miss(self):
        bad = "internal,T99,0,0,0.016,0,15,1,1,0"
        lines = csv_text(internal_miss=(1, 2)).splitlines()
        lines = [line if not line.startswith("internal,T1,") else bad for line in lines]
        code, out = self.run_cli("\n".join(lines) + "\n")
        self.assertEqual(code, 1)
        data = json.loads(out)
        self.assertEqual(data["unsafe_trials"], 1)
        self.assertEqual(data["status"], "fail")

    def test_unsafe_fields_fail(self):
        cases = [
            "internal,T1,0.001,0,0,0,0,1,1,0",
            "internal,T1,0,0.5,0,0,0,1,1,0",
            "internal,T1,0,0,-0.0151,0,0,1,1,0",
            "internal,T1,0,0,0,0.1,0,1,1,0",
            "internal,T1,0,0,0,0,0,1,1,1",
        ]
        for bad in cases:
            with self.subTest(bad=bad):
                lines = csv_text().splitlines()
                lines = [bad if line.startswith("internal,T1,") else line for line in lines]
                code, out = self.run_cli("\n".join(lines) + "\n")
                self.assertEqual(code, 1)
                self.assertGreaterEqual(json.loads(out)["unsafe_trials"], 1)

    def test_negative_speed_and_threshold_error_capture(self):
        lines = csv_text().splitlines()
        lines = [
            "internal,T1,0,0,-0.015,0,-10,1,1,0" if line.startswith("internal,T1,") else line
            for line in lines
        ]
        code, out = self.run_cli("\n".join(lines) + "\n")
        self.assertEqual(code, 0)

    def test_official_miss_fails(self):
        code, out = self.run_cli(csv_text(official_miss=(3,)))
        self.assertEqual(code, 1)
        self.assertEqual(json.loads(out)["official_captured"], 9)

    def test_one_contact_not_captured(self):
        lines = csv_text().splitlines()
        lines = [
            "official,T2,0,0,0,0,0,1,0,0" if line.startswith("official,T2,") else line
            for line in lines
        ]
        code, out = self.run_cli("\n".join(lines) + "\n")
        self.assertEqual(code, 1)
        self.assertEqual(json.loads(out)["official_captured"], 9)

    def test_invalid_inputs_exit_2(self):
        base = csv_text()
        cases = {
            "header": base.replace("crab_deg", "crab", 1),
            "phase": base.replace("internal,T1,", "other,T1,", 1),
            "dup": base + "internal,T1,0,0,0,0,0,1,1,0\n",
            "nan": base.replace("internal,T1,0,0,0.015", "internal,T1,0,0,NaN", 1),
            "inf": base.replace("internal,T1,0,0,0.015", "internal,T1,0,0,inf", 1),
            "token": base.replace("internal,T1,0,0,0.015", "internal,T1,0,0,1e-3", 1),
            "cols": base.replace(
                "internal,T1,0,0,0.015,0,-3.2,1,1,0", "internal,T1,0,0,0.015,0,-3.2,1,1", 1
            ),
            "switch": base.replace(
                "internal,T1,0,0,0.015,0,-3.2,1,1,0", "internal,T1,0,0,0.015,0,-3.2,2,1,0", 1
            ),
            "retries": base.replace(
                "internal,T1,0,0,0.015,0,-3.2,1,1,0", "internal,T1,0,0,0.015,0,-3.2,1,1,-1", 1
            ),
            "empty": "",
        }
        for name, text in cases.items():
            with self.subTest(name=name):
                code, out = self.run_cli(text)
                self.assertEqual(code, 2, out)
                self.assertEqual(json.loads(out)["status"], "invalid")

    def test_wrong_trial_count_fails(self):
        base = csv_text()
        for name, text in {
            "extra_internal": base + "internal,T21,0,0,0,0,0,1,1,0\n",
            "missing_official": "\n".join(base.splitlines()[:-1]) + "\n",
        }.items():
            with self.subTest(name=name):
                code, out = self.run_cli(text)
                self.assertEqual(code, 1)
                self.assertEqual(json.loads(out)["status"], "fail")

    def test_duplicate_trial_id_within_phase_invalid(self):
        base = csv_text()
        extra = "official,T1,0,0,0,0,0,1,1,0\n"
        code, out = self.run_cli(base + extra)
        self.assertEqual(code, 2)

    def test_duplicate_id_across_phases_allowed(self):
        # trial IDs are unique per phase, so internal T1 and official T1 coexist
        code, _ = self.run_cli(csv_text())
        self.assertEqual(code, 0)

    def test_stdin(self):
        p = subprocess.run(
            [sys.executable, capture_audit.__file__],
            input=csv_text(),
            capture_output=True,
            text=True,
        )
        self.assertEqual(p.returncode, 0)


if __name__ == "__main__":
    unittest.main()
