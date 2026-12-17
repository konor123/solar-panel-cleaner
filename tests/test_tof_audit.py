"""Offline ToF recording checks, including gaps at both interval boundaries."""

import json
import os
from pathlib import Path
import subprocess
import sys

import pytest

from spc_safety.tof_audit import audit_tof

CHANNELS = ("tof2_left", "tof3_right", "tof4_front")
START = 10_000_000_000
STEP = 250_000_000
END = START + 1800_000_000_000
WINDOW = dict(start_ns=START, end_ns=END, deadline_ms=250)


def samples():
    for seq, stamp in enumerate(range(START + STEP, END, STEP), 1):
        for channel in CHANNELS:
            yield channel, seq, stamp, stamp


def test_full_window_exact_deadline():
    report = audit_tof(samples(), **WINDOW)
    assert report.passed
    assert set(report.channels) == set(CHANNELS)
    for stats in report.channels.values():
        assert stats.samples == 7199
        assert stats.max_age_ns == STEP
        assert stats.deadline_misses == 0


def test_incomplete_window_or_absent_channel():
    assert not audit_tof(samples(), **{**WINDOW, "end_ns": END - 1}).passed
    assert not audit_tof([], **WINDOW).passed
    report = audit_tof((s for s in samples() if s[0] != CHANNELS[2]), **WINDOW)
    assert not report.passed
    assert report.channels[CHANNELS[2]].samples == 0


@pytest.mark.parametrize("seq", [1, 75, 7199])
def test_omitted_sample_including_first_and_last(seq):
    rows = (s for s in samples() if s[:2] != (CHANNELS[0], seq))
    report = audit_tof(rows, **WINDOW)
    assert not report.passed
    stats = report.channels[CHANNELS[0]]
    assert stats.missing == (1 if seq == 75 else 0)
    assert stats.deadline_misses == 1
    assert stats.max_age_ns == 2 * STEP


def test_previous_acquisition_must_be_fresh_until_next_receipt():
    rows = list(samples())
    ch, seq, acq, rx = rows[5]
    rows[5] = ch, seq, acq, rx + 1
    report = audit_tof(rows, **WINDOW)
    assert not report.passed
    assert report.channels[ch].max_age_ns == STEP + 1


@pytest.mark.parametrize(("seq", "acq", "counter"), [
    (1, START + 2 * STEP, "sequence_errors"),
    (3, START + 2 * STEP, "missing"),
    (2, START + STEP, "acquisition_errors"),
])
def test_invalid_advancement(seq, acq, counter):
    rows = list(samples())
    ch, _, _, rx = rows[3]
    rows[3] = ch, seq, acq, rx
    report = audit_tof(rows, **WINDOW)
    assert not report.passed
    assert getattr(report.channels[ch], counter) == 1


@pytest.mark.parametrize("override", [
    {"deadline_ms": 0}, {"deadline_ms": 251}, {"deadline_ms": True},
    {"end_ns": START}, {"start_ns": -1}, {"end_ns": 2**64},
])
def test_reject_invalid_window(override):
    with pytest.raises(ValueError):
        audit_tof([], **{**WINDOW, **override})


@pytest.mark.parametrize("row", [
    ("tof1_rear", 1, START, START),
    ("tof2_left", 2**32, START, START),
    ("tof2_left", 0, START - 1, START),
    ("tof2_left", 0, START + 1, START),
    ("tof2_left", 0, END, END + 1),
    ("tof2_left", 0, START, START + 1),
])
def test_malformed_or_reordered_sample(row):
    with pytest.raises(ValueError):
        audit_tof([next(samples()), row], **WINDOW)


def _cli(data):
    root = Path(__file__).resolve().parents[1]
    return subprocess.run(
        [sys.executable, "-m", "spc_safety.tof_audit", "--start-ns", str(START),
         "--end-ns", str(END), "--deadline-ms", "250"],
        input=data, text=True, capture_output=True, timeout=10,
        env={**os.environ, "PYTHONPATH": str(root / "src/spc_safety")},
    )


def test_cli_distinguishes_pass_failing_window_and_unusable_input():
    header = "channel,seq,acq_ns,received_ns,status\n"
    rows = "".join(f"{ch},{seq},{acq},{rx},0\n" for ch, seq, acq, rx in samples())
    result = _cli(header + rows)
    assert result.returncode == 0
    assert json.loads(result.stdout)["passed"] is True
    result = _cli(header)
    assert result.returncode == 1
    assert json.loads(result.stdout)["passed"] is False
    for data in [rows, header + "bad\n", header + rows.replace(",0\n", ",1\n", 1)]:
        result = _cli(data)
        assert result.returncode == 2
        assert not result.stdout
