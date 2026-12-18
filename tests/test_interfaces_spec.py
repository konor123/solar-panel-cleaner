"""Minimal contract checks for ROS 2 interface definitions and safe defaults."""

from pathlib import Path
import re
import yaml

REPO_ROOT = Path(__file__).resolve().parents[1]
IFACE_DIR = REPO_ROOT / "src" / "spc_interfaces"
PARAMS_PATH = REPO_ROOT / "config" / "spc_params.yaml"

EXPECTED_MSGS = [
    "msg/SafetyState.msg",
    "msg/DriveCommand.msg",
    "msg/TofArray.msg",
    "msg/GridObservation.msg",
    "msg/CameraGridFeatures.msg",
    "msg/LocalizationHealth.msg",
    "msg/DockFaceObservation.msg",
    "msg/DockingStatus.msg",
    "msg/HardwareStatus.msg",
]

EXPECTED_SRVS = [
    "srv/SetArmState.srv",
    "srv/ResetSafetyLatch.srv",
]

ALLOWED_BASE_TYPES = {
    "bool",
    "int8",
    "uint8",
    "int16",
    "uint16",
    "int32",
    "uint32",
    "int64",
    "uint64",
    "float32",
    "float64",
    "string",
    "std_msgs/Header",
}


def _parse_ros_fields(text: str, is_srv: bool = False) -> list[tuple[str, str]]:
    if is_srv:
        parts = [line.strip() for line in text.splitlines() if line.strip() == "---"]
        assert len(parts) == 1, "Service must have exactly one --- separator"
        req_text, res_text = text.split("---", 1)
        return _parse_ros_fields(req_text, False) + _parse_ros_fields(res_text, False)
    fields: list[tuple[str, str]] = []
    for raw_line in text.splitlines():
        line = raw_line.split("#", 1)[0].strip()
        if not line:
            continue
        if "=" in line:
            decl, _ = line.split("=", 1)
            ftype, name = decl.strip().split()
            assert re.fullmatch(r"[A-Z][A-Z0-9_]*", name), f"Bad constant name: {name}"
        else:
            ftype, name = line.split()
            assert re.fullmatch(r"[a-z][a-z0-9_]*", name), f"Bad field name: {name}"
        base_type = re.sub(r"\[[24]?\]$", "", ftype)
        assert base_type in ALLOWED_BASE_TYPES, f"Disallowed ROS 2 type: {ftype}"
        fields.append((ftype, name))
    return fields


def test_ros2_interfaces_listed_and_syntactically_valid() -> None:
    cmake_text = (IFACE_DIR / "CMakeLists.txt").read_text(encoding="utf-8")
    pkg_text = (IFACE_DIR / "package.xml").read_text(encoding="utf-8")
    assert "rosidl_default_generators" in pkg_text
    assert "rosidl_interface_packages" in pkg_text

    parsed_types: dict[str, dict[str, str]] = {}
    for rel in EXPECTED_MSGS + EXPECTED_SRVS:
        path = IFACE_DIR / rel
        assert path.is_file(), f"Missing interface file: {rel}"
        assert f'"{rel}"' in cmake_text, f"{rel} not listed in CMakeLists.txt"
        pairs = _parse_ros_fields(path.read_text(encoding="utf-8"), is_srv=rel.endswith(".srv"))
        assert pairs, f"Empty interface: {rel}"
        parsed_types[rel] = {name: ftype for ftype, name in pairs}

    assert {"session_id", "is_live_snapshot", "first_fault_reason"} <= set(parsed_types["msg/SafetyState.msg"])
    assert {"session_id", "seq", "ttl_ms", "stamp_monotonic_ns"} <= set(parsed_types["msg/DriveCommand.msg"])
    tof_fields = parsed_types["msg/TofArray.msg"]
    for arr_field in ("acq_monotonic_ns", "channel_seq", "range_mm", "status"):
        assert tof_fields[arr_field].endswith("[4]")


def test_default_params_enforce_no_go_safe_defaults() -> None:
    params = yaml.safe_load(PARAMS_PATH.read_text(encoding="utf-8"))
    assert params["system"]["mode"] == "shadow"

    p0 = params["p0_gates"]
    for key in (
        "real_drop_protection_verified",
        "unpowered_hold_verified",
        "bms_regen_verified",
        "stop_margin_verified",
        "rear_drop_protection_verified",
        "bridge_and_guides_verified",
        "flat_ground_test",
        "ground_beyond_panel_supported",
        "roller_default_enabled",
    ):
        assert p0[key] is False
    assert p0["reverse_budget_mm"] == 0.0
    assert p0["derived_tof_deadline_ms"] == 0.0

    tof = params["tof_windows_mm"]
    assert tof["calibrated"] is False
    for ch in ("tof2_left", "tof3_right", "tof4_front"):
        assert tof[ch]["max_mm"] < 276

    ctrl = params["control"]
    assert ctrl["primary_sweep_axis"] == "x"
    assert ctrl["auto_vertical_fallback_allowed"] is False
    assert ctrl["dock_exclusion_clearance_m"] >= 0.60
