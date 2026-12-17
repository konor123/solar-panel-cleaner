"""Stage 0 contract tests for spc_bringup.config.load_config."""

from pathlib import Path

import pytest
import yaml

from spc_bringup.config import load_config, select_mode

REPO_ROOT = Path(__file__).resolve().parents[1]
PARAMS_PATH = REPO_ROOT / "config" / "spc_params.yaml"
VERIFIED_KEYS = (
    "real_drop_protection_verified", "unpowered_hold_verified", "bms_regen_verified",
    "stop_margin_verified", "rear_drop_protection_verified", "bridge_and_guides_verified",
)
P0_KEYS = VERIFIED_KEYS + (
    "flat_ground_test", "ground_beyond_panel_supported", "reverse_budget_mm",
    "derived_tof_deadline_ms", "roller_default_enabled", "required_consecutive_valid_tof_sets",
    "min_hold_duration_s", "max_hold_creep_mm",
)
TOF_CHANNELS = ["tof2_left", "tof3_right", "tof4_front"]
_MISSING = object()


def _reject(tmp_path, dotted_path, value=_MISSING) -> None:
    params = yaml.safe_load(PARAMS_PATH.read_text(encoding="utf-8"))
    keys = dotted_path.split(".")
    target = params
    for key in keys[:-1]:
        target = target[key]
    if value is _MISSING:
        del target[keys[-1]]
    else:
        target[keys[-1]] = value
    path = tmp_path / "spc_params.yaml"
    path.write_text(yaml.safe_dump(params, sort_keys=False), encoding="utf-8")
    with pytest.raises(ValueError):
        load_config(path)


def test_shipped_config_is_valid() -> None:
    shipped = yaml.safe_load(PARAMS_PATH.read_text(encoding="utf-8"))
    loaded = load_config(PARAMS_PATH)
    assert isinstance(loaded, dict)
    assert loaded["system"]["ros_domain_id"] == shipped["system"]["ros_domain_id"]
    assert loaded["p0_gates"]["required_consecutive_valid_tof_sets"] == 3
    assert set(TOF_CHANNELS) <= set(loaded["tof_windows_mm"])


def test_malformed_yaml_rejected(tmp_path) -> None:
    path = tmp_path / "malformed.yaml"
    path.write_text(PARAMS_PATH.read_text(encoding="utf-8") + "broken: [\n", encoding="utf-8")
    with pytest.raises(ValueError):
        load_config(path)


def test_duplicate_mapping_keys_rejected(tmp_path) -> None:
    text = PARAMS_PATH.read_text(encoding="utf-8").replace(
        "  ros_domain_id: 42\n",
        "  ros_domain_id: 43\n  ros_domain_id: 42\n",
    )
    path = tmp_path / "duplicate.yaml"
    path.write_text(text, encoding="utf-8")
    with pytest.raises(ValueError):
        load_config(path)


@pytest.mark.parametrize("key", P0_KEYS)
def test_missing_required_p0_gate_rejected(tmp_path, key) -> None:
    _reject(tmp_path, f"p0_gates.{key}")


@pytest.mark.parametrize(
    ("path", "value"),
    [
        ("p0_gates.roller_default_enabled", True),
        ("control.auto_vertical_fallback_allowed", True),
    ],
)
def test_unsafe_fallback_flags_rejected(tmp_path, path, value) -> None:
    _reject(tmp_path, path, value)


@pytest.mark.parametrize("domain", [-1, 102, "42"])
def test_bad_ros_domain_rejected(tmp_path, domain) -> None:
    _reject(tmp_path, "system.ros_domain_id", domain)


@pytest.mark.parametrize("rmw", ["", "rmw_invalid_cpp"])
def test_bad_rmw_rejected(tmp_path, rmw) -> None:
    _reject(tmp_path, "system.rmw_implementation", rmw)


@pytest.mark.parametrize("mode", ["", "manual", None])
def test_bad_mode_rejected(tmp_path, mode) -> None:
    _reject(tmp_path, "system.mode", mode)


@pytest.mark.parametrize(
    "path",
    ["p0_gates.derived_tof_deadline_ms", "p0_gates.reverse_budget_mm"],
)
@pytest.mark.parametrize("value", [float("nan"), float("inf"), float("-inf")])
def test_nonfinite_budget_values_rejected(tmp_path, path, value) -> None:
    _reject(tmp_path, path, value)


@pytest.mark.parametrize("key", VERIFIED_KEYS)
@pytest.mark.parametrize("value", [1, "false"])
def test_non_boolean_verified_flags_rejected(tmp_path, key, value) -> None:
    _reject(tmp_path, f"p0_gates.{key}", value)


@pytest.mark.parametrize("sets", [-1, 0, 1, 2])
def test_required_tof_sets_below_three_rejected(tmp_path, sets) -> None:
    _reject(tmp_path, "p0_gates.required_consecutive_valid_tof_sets", sets)


@pytest.mark.parametrize("channel", TOF_CHANNELS)
def test_missing_tof_channel_rejected(tmp_path, channel) -> None:
    _reject(tmp_path, f"tof_windows_mm.{channel}")


@pytest.mark.parametrize("channel", TOF_CHANNELS)
@pytest.mark.parametrize("max_mm", [276, 300])
def test_tof_window_max_at_floor_trap_rejected(tmp_path, channel, max_mm) -> None:
    _reject(tmp_path, f"tof_windows_mm.{channel}.max_mm", max_mm)


@pytest.mark.parametrize("channel", TOF_CHANNELS)
@pytest.mark.parametrize("side", ["below_min", "above_max"])
def test_tof_nominal_outside_window_rejected(tmp_path, channel, side) -> None:
    window = yaml.safe_load(PARAMS_PATH.read_text(encoding="utf-8"))["tof_windows_mm"][channel]
    nominal = window["min_mm"] - 1 if side == "below_min" else window["max_mm"] + 1
    _reject(tmp_path, f"tof_windows_mm.{channel}.nominal_mm", nominal)


@pytest.mark.parametrize("ttl", [100.1, 101])
def test_command_ttl_above_100_rejected(tmp_path, ttl) -> None:
    _reject(tmp_path, "timing_and_qos.command_ttl_ms", ttl)


@pytest.mark.parametrize("speed", [0.0151, 0.02])
def test_dock_final_speed_cap_rejected(tmp_path, speed) -> None:
    _reject(tmp_path, "docking.dock_final_max_speed_mps", speed)


def test_mode_selection_never_activates_autonomy():
    config = load_config(PARAMS_PATH)
    assert select_mode(config, "") == "shadow"
    assert select_mode(config, "vendor") == "vendor"
    with pytest.raises(ValueError):
        select_mode(config, "unknown")
    for key in VERIFIED_KEYS:
        config["p0_gates"][key] = True
    config["p0_gates"]["derived_tof_deadline_ms"] = 50
    config["tof_windows_mm"]["calibrated"] = True
    config["system"]["mode"] = "autonomy"
    for override in ("", "autonomy"):
        with pytest.raises(ValueError, match="NO-GO"):
            select_mode(config, override)


@pytest.mark.parametrize(("path", "value"), [
    ("p0_gates.reverse_budget_mm", 1.0),
    ("p0_gates.derived_tof_deadline_ms", -1),
    ("p0_gates.min_hold_duration_s", 599),
    ("p0_gates.max_hold_creep_mm", 2.1),
    ("tof_windows_mm.calibrated", "false"),
    ("control.dock_exclusion_clearance_m", 0.59),
    ("docking.auto_retry_limit", 1),
])
def test_limits_and_types(tmp_path, path, value):
    _reject(tmp_path, path, value)
