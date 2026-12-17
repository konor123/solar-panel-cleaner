import pytest

from tools.p1_replay import CASES, FRAMES, replay, sequence


@pytest.fixture(scope="module")
def frames():
    return list(sequence())


@pytest.mark.parametrize("fault", CASES)
def test_offline_fault_injection(frames, fault):
    result = replay(frames, fault)
    assert result.silent_misindices == 0 and result.peak_error_mm <= 1
    if fault == "clean":
        assert result.accepted == FRAMES - 1 and result.first_alarm is None
    else:
        assert result.first_alarm == CASES[fault]
        assert result.alarm_frame == (9 if fault == "loss" else 4)
        assert result.accepted == 3
