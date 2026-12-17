import csv
import json

import pytest

from tools import load_audit

S = 1_000_000_000
MS = 1_000_000
DURATION_S = 30 * 60
DURATION_NS = DURATION_S * S
END = DURATION_NS


def frame(camera, exposure_ns, latency_ns=20 * MS, valid=1, throttled=0, miss=0, temp=55.0):
    return [camera, exposure_ns, exposure_ns + latency_ns, valid, throttled, miss, temp]


def write_csv(path, rows, header=None):
    with path.open("w", newline="", encoding="utf-8") as handle:
        writer = csv.writer(handle, lineterminator="\n")
        writer.writerow(load_audit.FIELDS if header is None else header)
        writer.writerows(rows)


def invoke(tmp_path, capsys, rows=None, *, header=None, content=None, start=0, end=END, hz=10):
    path = tmp_path / "load.csv"
    if content is not None:
        path.write_text(content, encoding="utf-8")
    else:
        write_csv(path, rows, header=header)
    code = load_audit.main(
        [str(path), "--start-ns", str(start), "--end-ns", str(end), "--hz", str(hz)]
    )
    captured = capsys.readouterr()
    return code, json.loads(captured.out)


def regular_rows(hz, latency_ns=20 * MS, temp=55.0):
    period = S // hz
    count = hz * DURATION_S
    rows = []
    for camera in ("front", "rear"):
        for i in range(count):
            rows.append(frame(camera, i * period, latency_ns, temp=temp))
    return rows


def test_pass_10hz_with_nearest_rank_boundary_and_reported_values(tmp_path, capsys):
    rows = []
    period = S // 10
    for i in range(18000):
        latency = 80 * MS if i < 17100 else 81 * MS
        temp = -5.5 if i == 0 else (61.25 if i == 17999 else 40.0)
        rows.append(frame("front", i * period, latency, temp=temp))
    for i in range(18000):
        rows.append(frame("rear", i * period, 80 * MS, temp=50.0))

    code, report = invoke(tmp_path, capsys, rows)

    assert code == 0
    assert report["passed"] is True
    assert report["hz"] == 10
    assert report["latency_limit_ms"] == 80.0
    assert report["interval"]["duration_s"] == 1800.0
    assert report["interval"]["duration_ok"] is True

    front = report["cameras"]["front"]
    assert front["valid_frames"] == 18000
    assert front["required_valid_frames"] == 18000
    assert front["effective_valid_rate_hz"] == 10.0
    assert front["rate_ok"] is True
    assert front["p95_latency_ms"] == 80.0
    assert front["latency_ok"] is True
    assert front["throttle_count"] == 0
    assert front["safety_miss_count"] == 0
    assert front["min_temperature_c"] == -5.5
    assert front["max_temperature_c"] == 61.25
    assert front["worst_valid_gap_ms"] == 100.0
    assert front["passed"] is True

    rear = report["cameras"]["rear"]
    assert rear["effective_valid_rate_hz"] == 10.0
    assert rear["p95_latency_ms"] == 80.0
    assert rear["passed"] is True


def test_15hz_requires_p95_at_most_55ms(tmp_path, capsys):
    code, report = invoke(tmp_path, capsys, regular_rows(15, 55 * MS), hz=15)
    assert code == 0
    assert report["latency_limit_ms"] == 55.0
    assert report["cameras"]["front"]["p95_latency_ms"] == 55.0
    assert report["cameras"]["front"]["latency_ok"] is True
    assert report["cameras"]["rear"]["latency_ok"] is True

    rows = regular_rows(15, 55 * MS)
    for row in rows:
        if row[0] == "front":
            row[2] = row[1] + 55 * MS + 1
    code, report = invoke(tmp_path, capsys, rows, hz=15)
    assert code == 1
    assert report["passed"] is False
    assert report["cameras"]["front"]["p95_latency_ms"] == 55.000001
    assert report["cameras"]["front"]["latency_ok"] is False
    assert report["cameras"]["rear"]["latency_ok"] is True


def test_worst_valid_gap_includes_both_interval_edges(tmp_path, capsys):
    exposures = [300 * MS + i * 100 * MS for i in range(17997)]
    exposures += [310 * MS, 320 * MS, 100_050 * MS]
    exposures.sort()
    assert len(exposures) == 18000 and len(set(exposures)) == 18000

    rows = [frame("front", exposure) for exposure in exposures]
    period = S // 10
    rows += [frame("rear", i * period) for i in range(18000)]

    code, report = invoke(tmp_path, capsys, rows)

    assert code == 0
    assert report["cameras"]["front"]["effective_valid_rate_hz"] == 10.0
    assert report["cameras"]["front"]["worst_valid_gap_ms"] == 300.0
    assert report["cameras"]["rear"]["worst_valid_gap_ms"] == 100.0


def test_failures_rate_latency_throttle_and_safety_miss(tmp_path, capsys):
    many = S // 10
    rows = [frame("front", i * many, 81 * MS) for i in range(17999)]
    rows += [
        frame("rear", i * many, 20 * MS, throttled=1 if i == 0 else 0, miss=1 if i == 1 else 0)
        for i in range(18000)
    ]

    code, report = invoke(tmp_path, capsys, rows)

    assert code == 1
    assert report["passed"] is False
    front = report["cameras"]["front"]
    assert front["rate_ok"] is False
    assert front["effective_valid_rate_hz"] < 10.0
    assert front["p95_latency_ms"] == 81.0
    assert front["latency_ok"] is False
    assert front["worst_valid_gap_ms"] == 200.0
    assert front["passed"] is False

    rear = report["cameras"]["rear"]
    assert rear["rate_ok"] is True
    assert rear["latency_ok"] is True
    assert rear["throttle_count"] == 1
    assert rear["safety_miss_count"] == 1
    assert rear["zero_throttle_and_miss_ok"] is False
    assert rear["passed"] is False


def test_explicit_interval_must_last_30_minutes_and_filters_rows(tmp_path, capsys):
    code, report = invoke(tmp_path, capsys, regular_rows(10), end=DURATION_NS - S)

    assert code == 1
    interval = report["interval"]
    assert interval["duration_s"] == 1799.0
    assert interval["duration_ok"] is False
    front = report["cameras"]["front"]
    assert front["valid_frames"] == 17990
    assert front["effective_valid_rate_hz"] == 10.0
    assert front["rate_ok"] is True
    assert front["passed"] is True
    assert report["passed"] is False


def test_no_valid_frames_reports_full_gap_and_no_p95(tmp_path, capsys):
    rows = [frame("front", i * 100 * MS, valid=0, temp=42.0) for i in range(10)]
    code, report = invoke(tmp_path, capsys, rows)

    assert code == 1
    front = report["cameras"]["front"]
    assert front["valid_frames"] == 0
    assert front["rate_ok"] is False
    assert front["p95_latency_ms"] is None
    assert front["latency_ok"] is False
    assert front["worst_valid_gap_ms"] == 1_800_000.0
    assert front["min_temperature_c"] == 42.0
    assert front["max_temperature_c"] == 42.0

    rear = report["cameras"]["rear"]
    assert rear["valid_frames"] == 0
    assert rear["p95_latency_ms"] is None
    assert rear["worst_valid_gap_ms"] == 1_800_000.0
    assert rear["min_temperature_c"] is None
    assert rear["max_temperature_c"] is None


def test_cameras_may_interleave_and_out_of_interval_rows_are_validated(tmp_path, capsys):
    rows = []
    period = S // 10
    for i in range(18000):
        rows.append(frame("front", i * period))
        rows.append(frame("rear", i * period))
    rows.append(frame("front", END, throttled=1))
    rows.append(frame("rear", END + period, miss=1, temp=70.0))

    code, report = invoke(tmp_path, capsys, rows)

    assert code == 0
    assert report["cameras"]["front"]["throttle_count"] == 0
    assert report["cameras"]["rear"]["safety_miss_count"] == 0
    assert report["cameras"]["rear"]["max_temperature_c"] == 55.0


BAD_HEADER = "camera,exposure_ns,done_ns,throttled,valid,safety_miss,temperature_c\n"
VALID_ROW = "front,0,10000000,1,0,0,55.0\n"


@pytest.mark.parametrize(
    "content",
    [
        "",
        "camera,exposure_ns,done_ns,valid,throttled,safety_miss,temperature_c,extra\n",
        BAD_HEADER + VALID_ROW,
        "camera,exposure_ns,done_ns,valid,throttled,safety_miss,temperature_c\n",
        "camera,exposure_ns,done_ns,valid,throttled,safety_miss,temperature_c\n"
        + VALID_ROW
        + "front,1,2,1,0,0\n",
        "camera,exposure_ns,done_ns,valid,throttled,safety_miss,temperature_c\n"
        + VALID_ROW
        + "top,100000000,110000000,1,0,0,55.0\n",
        "camera,exposure_ns,done_ns,valid,throttled,safety_miss,temperature_c\n"
        + VALID_ROW
        + "front,100000000,110000000,2,0,0,55.0\n",
        "camera,exposure_ns,done_ns,valid,throttled,safety_miss,temperature_c\n"
        + VALID_ROW
        + "front,100000000,110000000,1,-1,0,55.0\n",
        "camera,exposure_ns,done_ns,valid,throttled,safety_miss,temperature_c\n"
        + VALID_ROW
        + "front,1.5,110000000,1,0,0,55.0\n",
        "camera,exposure_ns,done_ns,valid,throttled,safety_miss,temperature_c\n"
        + VALID_ROW
        + "front,-1,110000000,1,0,0,55.0\n",
        "camera,exposure_ns,done_ns,valid,throttled,safety_miss,temperature_c\n"
        + VALID_ROW
        + "front,100000000,110000000,1,0,0,nan\n",
        "camera,exposure_ns,done_ns,valid,throttled,safety_miss,temperature_c\n"
        + VALID_ROW
        + "front,100000000,110000000,1,0,0,inf\n",
        "camera,exposure_ns,done_ns,valid,throttled,safety_miss,temperature_c\n"
        + VALID_ROW
        + "front,100000000,90000000,1,0,0,55.0\n",
        "camera,exposure_ns,done_ns,valid,throttled,safety_miss,temperature_c\n"
        + VALID_ROW
        + "front,0,10000000,1,0,0,55.0\n",
        "camera,exposure_ns,done_ns,valid,throttled,safety_miss,temperature_c\n"
        + VALID_ROW
        + "front,0,0,1,0,0,55.0\n",
        "camera,exposure_ns,done_ns,valid,throttled,safety_miss,temperature_c\n"
        + VALID_ROW
        + "rear,100000000,110000000,1,0,0,55.0\nrear,90000000,91000000,1,0,0,55.0\n",
        "camera,exposure_ns,done_ns,valid,throttled,safety_miss,temperature_c\n"
        + VALID_ROW
        + "front,100000000, 110000000,1,0,0,55.0\n",
        "camera,exposure_ns,done_ns,valid,throttled,safety_miss,temperature_c\n"
        + VALID_ROW
        + "front,100000000,110000000,1,0,0, 55.0\n",
    ],
    ids=[
        "empty",
        "extra-header-column",
        "swapped-header-columns",
        "header-only-is-not-an-input-error",
        "short-row",
        "bad-camera",
        "bad-valid-flag",
        "bad-throttle-flag",
        "fractional-timestamp",
        "negative-timestamp",
        "nan-temperature",
        "inf-temperature",
        "done-before-exposure",
        "duplicate-exposure",
        "duplicate-exposure-second",
        "decreasing-exposure",
        "whitespace-timestamp",
        "whitespace-temperature",
    ],
)
def test_strict_schema_and_finite_input_errors(tmp_path, capsys, content):
    # Header-only is well-formed input: it evaluates as a failed 30-minute run.
    if content.endswith("temperature_c\n") and content.count("\n") == 1:
        code, report = invoke(tmp_path, capsys, content=content)
        assert code == 1
        assert report["cameras"]["front"]["rate_ok"] is False
        return

    code, report = invoke(tmp_path, capsys, content=content)
    assert code == 2
    assert report["status"] == "error"
    assert isinstance(report["error"], str) and report["error"]


def test_invalid_cli_arguments_and_missing_file_return_2(tmp_path, capsys):
    path = tmp_path / "load.csv"
    write_csv(path, regular_rows(10))

    for argv in (
        [str(path), "--start-ns", "0", "--end-ns", str(END), "--hz", "12"],
        [str(path), "--start-ns", "0", "--end-ns", str(END)],
        [str(path), "--start-ns", "-1", "--end-ns", str(END), "--hz", "10"],
        [str(path), "--start-ns", str(END), "--end-ns", str(END - 1), "--hz", "10"],
        [str(path), "--start-ns", str(END), "--end-ns", str(END), "--hz", "10"],
        [str(tmp_path / "missing.csv"), "--start-ns", "0", "--end-ns", str(END), "--hz", "10"],
    ):
        code = load_audit.main(argv)
        captured = capsys.readouterr()
        report = json.loads(captured.out)
        assert code == 2
        assert report["status"] == "error"
        assert report["error"]
