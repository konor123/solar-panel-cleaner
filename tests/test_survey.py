import copy
import json
import math

import pytest
from spc_bringup.survey import load_survey

CHILDREN = [
    "front_cam",
    "rear_cam",
    "imu760",
    "tof1",
    "tof2",
    "tof3",
    "tof4",
    "roller_brush",
]


def base():
    return {
        "approved": True,
        "frame": "panel_map",
        "bounds_m": [-1, -2, 3, 4],
        "transforms": [
            {
                "parent": "base_link",
                "child": child,
                "xyz_m": [0.1, -0.2, 0.3],
                "xyzw": [0.0, 0.0, 0.0, 1.0],
            }
            for child in CHILDREN
        ],
    }


def write(tmp_path, obj):
    path = tmp_path / "survey.json"
    path.write_text(json.dumps(obj), encoding="utf-8")
    return path


def write_raw(tmp_path, text):
    path = tmp_path / "survey.json"
    path.write_text(text, encoding="utf-8")
    return path


def test_valid_roundtrip(tmp_path):
    obj = base()
    assert load_survey(write(tmp_path, obj)) == obj


def test_valid_rotated_quaternion_and_negative_sign(tmp_path):
    obj = base()
    s = math.sqrt(0.5)
    obj["transforms"][0]["xyzw"] = [-s, 0.0, 0.0, -s]
    assert load_survey(write(tmp_path, obj)) == obj


def mutate(path, value):
    def apply(obj):
        target = obj
        for key in path[:-1]:
            target = target[key]
        target[path[-1]] = value

    return apply


def delete(path):
    def apply(obj):
        target = obj
        for key in path[:-1]:
            target = target[key]
        del target[path[-1]]

    return apply


TESTS = [
    (mutate(["approved"], False), "disapproved"),
    (mutate(["approved"], 1), "bool coercion approved"),
    (mutate(["approved"], "true"), "string approved"),
    (mutate(["frame"], "map"), "wrong frame"),
    (mutate(["frame"], 1), "frame not string"),
    (mutate(["bounds_m"], [-1, -2, 3]), "short bounds"),
    (mutate(["bounds_m"], [-1, -2, 3, 4, 5]), "long bounds"),
    (mutate(["bounds_m"], [-1, -2, -1, 4]), "zero width"),
    (mutate(["bounds_m"], [1, -2, 1, 4]), "zero width equal"),
    (mutate(["bounds_m"], [-1, 2, 3, 2]), "zero height"),
    (mutate(["bounds_m"], [-1, -2, 3, True]), "bool bound"),
    (mutate(["bounds_m"], [-1, -2, 3, "4"]), "string bound"),
    (mutate(["bounds_m"], [-1, -2, 3, None]), "null bound"),
    (mutate(["transforms"], {}), "transforms not list"),
    (mutate(["transforms"], []), "no transforms"),
    (mutate(["transforms", 0, "parent"], "panel_odom"), "wrong parent"),
    (mutate(["transforms", 0, "parent"], 1), "parent not string"),
    (mutate(["transforms", 0, "child"], "unknown_cam"), "extra child"),
    (mutate(["transforms", 1, "child"], "front_cam"), "duplicate child"),
    (mutate(["transforms", 0, "xyz_m"], [0.1, -0.2]), "short xyz"),
    (mutate(["transforms", 0, "xyz_m"], [0.1, -0.2, 0.3, 0.4]), "long xyz"),
    (mutate(["transforms", 0, "xyz_m"], [0.1, True, 0.3]), "bool xyz"),
    (mutate(["transforms", 0, "xyz_m"], [0.1, "0.2", 0.3]), "string xyz"),
    (mutate(["transforms", 0, "xyz_m"], [0.1, None, 0.3]), "null xyz"),
    (mutate(["transforms", 0, "xyz_m"], [0.1, -0.2, 1e400]), "inf xyz"),
    (mutate(["transforms", 0, "xyzw"], [0.0, 0.0, 0.0]), "short quaternion"),
    (mutate(["transforms", 0, "xyzw"], [0.0, 0.0, 0.0, 1.0, 0.0]), "long quaternion"),
    (mutate(["transforms", 0, "xyzw"], [0.0, 0.0, 0.0, 2.0]), "non-unit quaternion"),
    (mutate(["transforms", 0, "xyzw"], [0.0, 0.0, 0.0, 0.0]), "zero quaternion"),
    (mutate(["transforms", 0, "xyzw"], [0.0, 0.0, 0.0, True]), "bool quaternion"),
    (mutate(["transforms", 0, "xyzw"], [0.0, 0.0, 0.0, "1"]), "string quaternion"),
    (mutate(["transforms", 0, "xyzw"], [0.0, 0.0, 0.0, 1.00001]), "off-unit quaternion"),
    (mutate(["transforms", 0, "extra"], 1), "unknown transform key"),
    (delete(["transforms", 0, "parent"]), "missing transform key"),
    (delete(["transforms", 0, "child"]), "missing child key"),
    (mutate(["unknown"], True), "unknown top key"),
    (delete(["approved"]), "missing approved"),
    (delete(["frame"]), "missing frame"),
    (delete(["bounds_m"]), "missing bounds_m"),
    (delete(["transforms"]), "missing transforms"),
]


@pytest.mark.parametrize(("mutator", "label"), TESTS)
def test_rejects_invalid(tmp_path, mutator, label):
    obj = base()
    mutator(obj)
    with pytest.raises(ValueError):
        load_survey(write(tmp_path, obj))


@pytest.mark.parametrize("missing", CHILDREN)
def test_rejects_missing_child(tmp_path, missing):
    obj = base()
    obj["transforms"] = [t for t in obj["transforms"] if t["child"] != missing]
    with pytest.raises(ValueError):
        load_survey(write(tmp_path, obj))


@pytest.mark.parametrize(
    "text",
    [
        '{"approved": true, "approved": true, "frame": "panel_map", "bounds_m": [0,0,1,1], "transforms": []}',
        '{"approved": true, "frame": "panel_map", "bounds_m": [0,0,1,1], "transforms": [], "transforms": []}',
    ],
)
def test_rejects_duplicate_top_keys(tmp_path, text):
    with pytest.raises(ValueError):
        load_survey(write_raw(tmp_path, text))


def test_rejects_duplicate_nested_key(tmp_path):
    tf = (
        '{"parent": "base_link", "parent": "base_link", "child": "front_cam", '
        '"xyz_m": [0, 0, 0], "xyzw": [0, 0, 0, 1]}'
    )
    text = (
        '{"approved": true, "frame": "panel_map", "bounds_m": [0, 0, 1, 1], '
        f'"transforms": [{tf}]}}'
    )
    with pytest.raises(ValueError):
        load_survey(write_raw(tmp_path, text))


@pytest.mark.parametrize("literal", ["NaN", "Infinity", "-Infinity"])
def test_rejects_nonfinite_literals(tmp_path, literal):
    text = (
        '{"approved": true, "frame": "panel_map", "bounds_m": [0, 0, 1, '
        f'{literal}], "transforms": []}}'
    )
    with pytest.raises(ValueError):
        load_survey(write_raw(tmp_path, text))


def test_rejects_nested_unknown_key_and_bool_coercion(tmp_path):
    obj = base()
    obj["transforms"][0]["meta"] = {}
    with pytest.raises(ValueError):
        load_survey(write(tmp_path, obj))


def test_input_not_mutated_on_success(tmp_path):
    obj = base()
    snapshot = copy.deepcopy(obj)
    result = load_survey(write(tmp_path, obj))
    assert result == snapshot
    result["transforms"][0]["xyz_m"][0] = 9.0
    assert snapshot["transforms"][0]["xyz_m"][0] == 0.1


def test_empty_whitespace_file(tmp_path):
    with pytest.raises(ValueError):
        load_survey(write_raw(tmp_path, " "))
