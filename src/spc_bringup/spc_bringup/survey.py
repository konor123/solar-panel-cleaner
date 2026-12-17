import json
import math

_CHILDREN = {
    "front_cam",
    "rear_cam",
    "imu760",
    "tof1",
    "tof2",
    "tof3",
    "tof4",
    "roller_brush",
}
_TOP_KEYS = {"approved", "frame", "bounds_m", "transforms"}
_TF_KEYS = {"parent", "child", "xyz_m", "xyzw"}


def _reject_constant(value):
    raise ValueError(f"non-finite number: {value}")


def _reject_duplicates(pairs):
    obj = {}
    for key, value in pairs:
        if key in obj:
            raise ValueError(f"duplicate key: {key}")
        obj[key] = value
    return obj


def _require_keys(obj, keys, label):
    if not isinstance(obj, dict) or set(obj) != keys:
        raise ValueError(f"invalid keys for {label}")


def _is_number(value):
    if type(value) not in (int, float):
        return False
    try:
        return math.isfinite(value)
    except OverflowError:
        return False


def _numbers(value, count, label):
    if not isinstance(value, list) or len(value) != count or not all(map(_is_number, value)):
        raise ValueError(f"invalid {label}")
    return value


def _validate(data):
    _require_keys(data, _TOP_KEYS, "survey")
    if data["approved"] is not True or data["frame"] != "panel_map":
        raise ValueError("survey must be approved for panel_map")
    xmin, ymin, xmax, ymax = _numbers(data["bounds_m"], 4, "bounds_m")
    if not (xmin < xmax and ymin < ymax):
        raise ValueError("bounds must have positive area")
    transforms = data["transforms"]
    if not isinstance(transforms, list):
        raise ValueError("transforms must be a list")
    seen = set()
    for tf in transforms:
        _require_keys(tf, _TF_KEYS, "transform")
        if tf["parent"] != "base_link":
            raise ValueError("wrong parent frame")
        child = tf["child"]
        if not isinstance(child, str) or child not in _CHILDREN:
            raise ValueError(f"unexpected child frame: {child}")
        if child in seen:
            raise ValueError(f"duplicate child frame: {child}")
        seen.add(child)
        _numbers(tf["xyz_m"], 3, "xyz_m")
        q = _numbers(tf["xyzw"], 4, "xyzw")
        if not math.isclose(math.hypot(*q), 1.0, rel_tol=0.0, abs_tol=1e-6):
            raise ValueError(f"non-unit quaternion for {child}")
    if seen != _CHILDREN:
        raise ValueError(f"missing child frames: {sorted(_CHILDREN - seen)}")
    return data


def load_survey(path):
    with open(path, encoding="utf-8") as fh:
        data = json.load(fh, object_pairs_hook=_reject_duplicates, parse_constant=_reject_constant)
    return _validate(data)
