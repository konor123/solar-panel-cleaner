import json
import subprocess
import sys

import pytest

from tools import encoder_audit as audit

HEADER = "side,direction,trial,reference_turns,encoder_turns\n"


def write(tmp_path, body, header=HEADER):
    path = tmp_path / "input.csv"
    path.write_text(header + body, encoding="utf-8")
    return path


def rows(values=("10", "10", "10")):
    return "".join(
        f"{s},{d},{t},10,{enc}\n"
        for s in ("left", "right")
        for d in ("forward", "reverse")
        for t, enc in zip((1, 2, 3), values)
    )


def run_cli(path):
    result = subprocess.run(
        [sys.executable, audit.__file__, str(path)],
        capture_output=True,
        text=True,
        check=False,
    )
    return result.returncode, json.loads(result.stdout)


def test_valid_and_json_cli(tmp_path):
    code, report = run_cli(write(tmp_path, rows()))
    assert code == 0 and report["ok"] is True and report["rows"] == 12
    assert report["max_abs_relative_error"] == 0
    assert report["max_repeatability_range"] == 0
    assert set(report["groups"]) == {
        "left/forward",
        "left/reverse",
        "right/forward",
        "right/reverse",
    }


def test_exact_boundaries_pass(tmp_path):
    report = audit.analyze(write(tmp_path, rows(("9.9", "10", "10"))))
    assert report["ok"] is True
    assert report["max_abs_relative_error"] == 0.01
    assert report["max_repeatability_range"] == 0.1
    assert report["max_repeatability_ratio"] == 0.01


@pytest.mark.parametrize(
    "values",
    [
        ("10.101", "10", "10"),
        ("9.899", "10", "10"),
        ("9.9", "10", "10.101"),
        ("10", "10", "10.1000001"),
    ],
)
def test_above_limit_fails(tmp_path, values):
    assert audit.analyze(write(tmp_path, rows(values)))["ok"] is False


@pytest.mark.parametrize(
    "bad",
    [
        "left,forward,1,10,10\n",
        "left,forward,1,10,0\n",
        "left,forward,1,10,-1\n",
        "left,forward,1,10,nan\n",
        "left,forward,1,10,inf\n",
        "left,forward,1,10, 10\n",
        "left,forward,1,10.01,10\n",
        "center,forward,1,10,10\n",
        "left,backward,1,10,10\n",
        "left,forward,0,10,10\n",
        "left,forward,1,10\n",
        "left,forward,01,10,10\n",
        "left,forward,1,10,1_0\n",
    ],
)
def test_rejects_bad_rows(tmp_path, bad):
    with pytest.raises(ValueError):
        audit.analyze(write(tmp_path, rows() + bad))


@pytest.mark.parametrize(
    "header",
    [
        "side,direction,trial,reference_turns\n",
        "side,direction,trial,reference_turns,encoder_turns,extra\n",
        "side,direction,trial,encoder_turns,reference_turns\n",
        "",
    ],
)
def test_strict_header(tmp_path, header):
    with pytest.raises(ValueError):
        audit.analyze(write(tmp_path, rows(), header))


def test_missing_trial_fails(tmp_path):
    with pytest.raises(ValueError):
        audit.analyze(write(tmp_path, "".join(rows().splitlines(True)[:-1])))


def test_cli_error_exit_and_json(tmp_path):
    code, report = run_cli(write(tmp_path, rows(), "bad,header\n"))
    assert code == 2 and report["ok"] is False and "error" in report
