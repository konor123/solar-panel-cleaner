from pathlib import Path

import pytest

from tools.window_audit import audit

CONFIG = Path(__file__).resolve().parents[1] / "config/spc_params.yaml"
DATA = """channel,range_mm,status
tof2_left,76,0
tof2_left,80,0
tof3_right,119,0
tof4_front,98,0
"""


def test_ranges_match_selected_config(tmp_path):
    path = tmp_path / "ranges.csv"
    path.write_text(DATA)
    report, code = audit(path, CONFIG)
    assert code == 0
    assert report["channels"]["tof2_left"]["median"] == 78
    path.write_text(DATA + "tof3_right,276,1\n")
    report, code = audit(path, CONFIG)
    assert code == 1 and report["channels"]["tof3_right"]["invalid"] == 1
    assert report["channels"]["tof3_right"]["out_of_window"] == 1
    path.write_text(DATA.replace("tof4_front,98,0\n", ""))
    assert audit(path, CONFIG)[0]["missing_channels"] == ["tof4_front"]


@pytest.mark.parametrize("row", ["tof2_left,65536,0", "tof1,50,0", "tof4_front,50,5", "a,b"])
def test_invalid_sample(tmp_path, row):
    path = tmp_path / "ranges.csv"
    path.write_text(DATA + row)
    with pytest.raises(ValueError):
        audit(path, CONFIG)


def test_rejects_floor_window(tmp_path):
    path = tmp_path / "bad.yaml"
    path.write_text(CONFIG.read_text().replace("max_mm: 150", "max_mm: 276"))
    with pytest.raises(ValueError):
        audit(None, path)
