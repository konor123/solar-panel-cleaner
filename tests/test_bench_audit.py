import json
import subprocess
import sys

import pytest

from tools import bench_audit as b


def make_row(**changes):
    row = {
        "fault": "brake",
        "trial": "t1",
        "detected": "1",
        "breach": "0",
        "restarted": "0",
        "L_m": "10",
        "D_m": "2",
        "displacement_m": "2",
        "error_m": "1",
        "hold_m": "1",
    }
    row.update(changes)
    return row


def dataset(per=30):
    rows = []
    for fault in b.FAULTS:
        for i in range(per):
            rows.append(make_row(fault=fault, trial=f"{fault}-{i}"))
    return rows


def to_csv(rows):
    lines = [",".join(b.HEADER)]
    lines.extend(",".join(r[k] for k in b.HEADER) for r in rows)
    return "\n".join(lines) + "\n"


def test_pass_and_cli(tmp_path):
    path = tmp_path / "pass.csv"
    path.write_text(to_csv(dataset()), encoding="utf-8")
    proc = subprocess.run(
        [sys.executable, str(b.__file__), str(path)], capture_output=True, text=True, check=False
    )
    assert proc.returncode == 0
    assert json.loads(proc.stdout) == {"counts": {f: 30 for f in b.FAULTS}, "failed_trials": []}


def test_strict_threshold_and_flags():
    rows = dataset()
    rows[0]["L_m"] = "5"
    rows[1].update(detected="0", breach="1", restarted="1")
    code, payload = b.evaluate(to_csv(rows))
    assert code == 1
    failed = {(x["fault"], x["trial"]): x["reasons"] for x in payload["failed_trials"]}
    assert failed == {
        ("brake", "brake-0"): ["L_margin"],
        ("brake", "brake-1"): ["missed", "breach", "restart"],
    }
    rows[1].update(detected="1", breach="0", restarted="0", L_m="5.0001")
    assert b.evaluate(to_csv(rows))[0] == 1  # rows[0] still at the boundary
    rows[0]["L_m"] = "5.0001"
    assert b.evaluate(to_csv(rows))[0] == 0


def test_incomplete():
    code, payload = b.evaluate(to_csv(dataset(per=29)))
    assert code == 1
    assert payload["counts"] == {f: 29 for f in b.FAULTS}
    assert payload["failed_trials"] == []


@pytest.mark.parametrize(
    "mutate",
    [
        lambda r: r[0].update(D_m="NaN"),
        lambda r: r[0].update(D_m="Infinity"),
        lambda r: r[0].update(D_m="1e1"),
        lambda r: r[0].update(D_m="-1"),
        lambda r: r[0].update(L_m="0"),
        lambda r: r[0].update(hold_m=""),
        lambda r: r[0].update(detected="2"),
        lambda r: r[0].update(fault="lidar"),
        lambda r: r[0].update(trial=""),
        lambda r: r[1].update(trial=r[0]["trial"]),
    ],
    ids=[
        "nan",
        "inf",
        "exponent",
        "negative",
        "zero-L",
        "blank",
        "flag",
        "fault",
        "empty-id",
        "duplicate-id",
    ],
)
def test_malformed(mutate):
    rows = dataset(per=2)
    mutate(rows)
    with pytest.raises(b.Malformed):
        b.evaluate(to_csv(rows))


def test_bad_header_and_cli_error(tmp_path):
    with pytest.raises(b.Malformed):
        b.evaluate(to_csv(dataset()).replace("hold_m", "hold"))
    path = tmp_path / "bad.csv"
    path.write_text("wrong\n", encoding="utf-8")
    proc = subprocess.run(
        [sys.executable, str(b.__file__), str(path)], capture_output=True, text=True, check=False
    )
    assert proc.returncode == 2
    assert "error" in json.loads(proc.stdout)
