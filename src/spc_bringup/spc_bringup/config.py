"""Validate the shared YAML before launch creates any ROS process."""

import math
from pathlib import Path

import yaml


MODES = ("shadow", "vendor", "autonomy")


class _UniqueLoader(yaml.SafeLoader):
    def construct_mapping(self, node, deep=False):
        keys = set()
        for key_node, _ in node.value:
            key = self.construct_object(key_node)
            if not isinstance(key, str) or key in keys:
                raise ValueError(f"Invalid or duplicate key at line {key_node.start_mark.line + 1}")
            keys.add(key)
        return super().construct_mapping(node, deep=deep)


def _check(condition, field):
    if not condition:
        raise ValueError(f"Invalid setting: {field}")


def _number(section, key):
    value = section[key]
    _check(type(value) in (float, int) and math.isfinite(value), key)
    return value


def _validate(data):
    system = data["system"]
    _check(system["mode"] in MODES, "system.mode")
    _check(system["workspace_root"] == "/userdata/solar_panel_cleaner_ws", "workspace_root")
    _check(type(system["ros_domain_id"]) is int and system["ros_domain_id"] == 42, "ros_domain_id")
    _check(system["rmw_implementation"] == "rmw_fastrtps_cpp", "rmw_implementation")

    gates = data["p0_gates"]
    for key in (
        "real_drop_protection_verified", "unpowered_hold_verified", "bms_regen_verified",
        "stop_margin_verified", "rear_drop_protection_verified", "bridge_and_guides_verified",
        "flat_ground_test", "ground_beyond_panel_supported",
    ):
        _check(type(gates[key]) is bool, key)
    _check(gates["roller_default_enabled"] is False, "roller_default_enabled")
    count = gates["required_consecutive_valid_tof_sets"]
    _check(type(count) is int and count >= 3, "required_consecutive_valid_tof_sets")
    _check(_number(gates, "min_hold_duration_s") >= 600, "min_hold_duration_s")
    _check(0 <= _number(gates, "max_hold_creep_mm") <= 2, "max_hold_creep_mm")
    _check(_number(gates, "derived_tof_deadline_ms") >= 0, "derived_tof_deadline_ms")
    budget = _number(gates, "reverse_budget_mm")
    _check(budget == 0 or (budget > 0 and gates["rear_drop_protection_verified"]
                           and gates["bridge_and_guides_verified"]), "reverse_budget_mm")

    windows = data["tof_windows_mm"]
    _check(type(windows["calibrated"]) is bool, "calibrated")
    for name in ("tof2_left", "tof3_right", "tof4_front"):
        channel = windows[name]
        low, nominal, high = (channel[key] for key in ("min_mm", "nominal_mm", "max_mm"))
        _check(all(type(x) is int for x in (low, nominal, high))
               and 0 < low < high < 276 and low <= nominal <= high, name)

    timing = data["timing_and_qos"]
    _check(_number(timing, "control_rate_hz") == 20, "control_rate_hz")
    for key, limit in (("control_deadline_ms", 50), ("command_ttl_ms", 100),
                       ("tof_diag_max_age_ms", 250), ("mcu_watchdog_ms", 500)):
        _check(type(timing[key]) is int and 0 < timing[key] <= limit, key)
    _check(timing["serial_device"] == "/dev/ttyS5" and timing["serial_baud"] == 115200,
           "serial_device/serial_baud")
    _check(_number(data["kinematics_and_stopping"], "safety_factor") >= 1.5, "safety_factor")
    _check(_number(data["localization"], "camera_min_rate_hz") >= 10, "camera_min_rate_hz")
    control = data["control"]
    _check(control["auto_vertical_fallback_allowed"] is False, "auto_vertical_fallback_allowed")
    _check(control["primary_sweep_axis"] == "x", "primary_sweep_axis")
    _check(_number(control, "dock_exclusion_clearance_m") >= 0.60, "dock_exclusion_clearance_m")
    dock = data["docking"]
    _check(0 < _number(dock, "dock_final_max_speed_mps") <= 0.015, "dock_final_max_speed_mps")
    _check(type(dock["auto_retry_limit"]) is int and dock["auto_retry_limit"] == 0, "auto_retry_limit")


def load_config(path: Path) -> dict:
    try:
        data = yaml.load(path.read_text(encoding="utf-8"), Loader=_UniqueLoader)
        _validate(data)
    except (yaml.YAMLError, KeyError, TypeError, OverflowError) as exc:
        raise ValueError(f"Invalid bringup configuration: {exc}") from exc
    return data


def select_mode(config: dict, requested: str) -> str:
    mode = requested or config["system"]["mode"]
    _check(mode in MODES, "mode")
    if mode == "autonomy":
        raise ValueError("NO-GO: autonomy requires verified P0 and exclusive hardware ownership")
    return mode
