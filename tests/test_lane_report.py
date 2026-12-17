import json
import os
from pathlib import Path
import subprocess
import sys

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from tools.lane_report import HEADER, _number, read_groups  # noqa: E402

CLI = ROOT / "tools" / "lane_report.py"


def row(run, direction, tool="0.005", yaw="0.5", trim="0.2", crab="1", trip="0"):
    return f"{run},{direction},{tool},{yaw},{trim},{crab},{trip}\n"


def write_csv(tmp_path, body, header=",".join(HEADER) + "\n", name="lanes.csv"):
    path = tmp_path / name
    path.write_text(header + body, encoding="utf-8")
    return path


def run_cli(path, spacing="0.5", cwd=ROOT):
    return subprocess.run(
        [sys.executable, str(CLI), str(path), "--spacing-m", spacing],
        cwd=cwd,
        env={**os.environ, "PYTHONPATH": str(ROOT / "src/spc_control")},
        text=True,
        capture_output=True,
        check=False,
    )


def passing_body():
    body = ""
    for direction, prefix in (("+X", "p"), ("-X", "n")):
        for index in range(5):
            run = f"{prefix}{index}"
            body += row(run, direction) + row(run, direction, tool="-0.01", yaw="-1")
    return body


def test_pass_emits_per_run_metrics_and_summary(tmp_path):
    path = write_csv(tmp_path, passing_body())
    result = run_cli(path)
    assert result.returncode == 0, result.stdout + result.stderr
    report = json.loads(result.stdout)
    assert len(report["runs"]) == 10
    first = report["runs"][0]
    assert first["run"] == "p0"
    assert first["direction"] == "+X"
    assert first["samples"] == 2
    assert first["accepted"] is True
    assert first["reasons"] == []
    assert first["p95_tool_error_m"] == pytest.approx(0.01)
    assert first["peak_yaw_error_deg"] == pytest.approx(1.0)
    assert first["coverage_margin_m"] == pytest.approx(
        first["effective_brush_width_m"] - 0.5 - 2 * first["max_tool_error_m"]
    )
    assert report["summary"] == {
        "accepted_by_direction": {"+X": 5, "-X": 5},
        "rejected": 0,
        "min_accepted_per_direction": 5,
        "passed": True,
        "reasons": [],
    }


def test_failing_audit_blocks_pass_even_with_sufficient_accepted(tmp_path):
    body = passing_body() + row("bad", "+X", trip="1")
    result = run_cli(write_csv(tmp_path, body))
    assert result.returncode == 1, result.stdout + result.stderr
    report = json.loads(result.stdout)
    rejected = report["runs"][-1]
    assert rejected["run"] == "bad"
    assert rejected["accepted"] is False
    assert rejected["reasons"] == ["SAFETY_TRIP"]
    assert report["summary"]["accepted_by_direction"] == {"+X": 5, "-X": 5}
    assert report["summary"]["rejected"] == 1
    assert report["summary"]["passed"] is False
    assert report["summary"]["reasons"] == ["REJECTED_RUNS"]


def test_insufficient_accepted_per_direction_fails(tmp_path):
    body = "".join(row(f"p{i}", "+X") for i in range(5))
    body += "".join(row(f"n{i}", "-X") for i in range(4))
    result = run_cli(write_csv(tmp_path, body))
    assert result.returncode == 1
    assert json.loads(result.stdout)["summary"]["reasons"] == [
        "INSUFFICIENT_ACCEPTED_-X"
    ]


def test_repeated_nonconsecutive_run_id_is_rejected(tmp_path):
    body = passing_body()
    body = body.replace("n0,-X", "p0,-X", 1)
    path = write_csv(tmp_path, body)
    groups = read_groups(path)
    repeated = [group for group in groups if group.run == "p0"]
    assert len(repeated) == 2
    assert all("REPEATED_RUN_ID" in group.reasons for group in repeated)
    result = run_cli(path)
    assert result.returncode == 1
    report = json.loads(result.stdout)
    assert report["runs"][0]["reasons"] == ["REPEATED_RUN_ID"]
    assert report["runs"][5]["reasons"] == ["REPEATED_RUN_ID"]


def test_mixed_direction_within_run_is_rejected(tmp_path):
    body = passing_body()
    body = body.replace("p1,+X,0.005", "p1,-X,0.005", 1)
    result = run_cli(write_csv(tmp_path, body))
    assert result.returncode == 1
    report = json.loads(result.stdout)
    mixed = report["runs"][1]
    assert mixed["run"] == "p1"
    assert mixed["accepted"] is False
    assert mixed["reasons"] == ["MIXED_DIRECTION"]


@pytest.mark.parametrize(
    ("header", "body", "spacing", "message"),
    [
        ("", "", "0.5", "empty CSV"),
        ("run,direction\n", "a,+X\n", "0.5", "header must be"),
        (",".join(HEADER) + "\n", "a,+X,0.1,1,0.2,3,0,extra\n", "0.5", "expected 7 columns"),
        (",".join(HEADER) + "\n", row("a", "Y"), "0.5", "invalid direction"),
        (",".join(HEADER) + "\n", row("a", "+X", trip="true"), "0.5", "invalid safety_trip"),
        (",".join(HEADER) + "\n", row("a", "+X", tool="nan"), "0.5", "non-finite tool_error_m"),
        (",".join(HEADER) + "\n", row("a", "+X", yaw="inf"), "0.5", "non-finite yaw_error_deg"),
        (",".join(HEADER) + "\n", row("a", "+X", trim="1e999"), "0.5", "non-finite trim_ratio"),
        (",".join(HEADER) + "\n", row("a", "+X", crab="1,0"), "0.5", "expected 7 columns"),
        (",".join(HEADER) + "\n", row("a", "+X", tool=" 0.1"), "0.5", "invalid tool_error_m"),
        (",".join(HEADER) + "\n", row(" a", "+X"), "0.5", "invalid run"),
        (",".join(HEADER) + "\n", row("a", "+X"), "nan", "--spacing-m must be finite and positive"),
        (",".join(HEADER) + "\n", row("a", "+X"), "0", "--spacing-m must be finite and positive"),
    ],
)
def test_malformed_input_exits_2(tmp_path, header, body, spacing, message):
    result = run_cli(write_csv(tmp_path, body, header=header), spacing=spacing)
    assert result.returncode == 2, result.stdout + result.stderr
    assert message in json.loads(result.stdout)["error"]


def test_missing_file_exits_2(tmp_path):
    result = run_cli(tmp_path / "missing.csv")
    assert result.returncode == 2
    assert json.loads(result.stdout)["error"]


@pytest.mark.parametrize("text", ["NaN", "inf", "-Infinity", "1e309"])
def test_nonfinite_numeric_tokens_rejected(text):
    with pytest.raises(ValueError):
        _number(text, 2, "tool_error_m")
