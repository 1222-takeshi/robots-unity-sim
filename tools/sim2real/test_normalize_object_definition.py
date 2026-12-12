"""normalize_object_definition のテスト（仕様 docs/sim2real/object_definition_schema.md §4・§6）。"""

import hashlib
from pathlib import Path

import pytest
import yaml

from normalize_object_definition import (
    content_hash,
    normalize_definition,
    normalized_bytes,
)

REPO_ROOT = Path(__file__).resolve().parents[2]

# 仕様 §6.1 の正規化テキストと確定ハッシュ
EXPECTED_TEXT = """\
center_to_render_origin:
  render_scale: 1.000000
  rotation_xyzw: [0.000000, 0.000000, 0.000000, 1.000000]
  translation_m: [0.000000, 0.000000, 0.000000]
colors:
  blue: [0.080000, 0.390000, 0.980000]
  green: [0.150000, 0.730000, 0.210000]
  red: [0.910000, 0.120000, 0.100000]
  yellow: [0.970000, 0.780000, 0.120000]
definition_version: 1
render_asset:
  kind: primitive
resolved:
  rest_center_height_m:
    reference_desk: 0.020000
rest_center_height:
  rule: support_surface_normal_distance
rest_posture:
  rotation_xyzw: [0.000000, 0.000000, 0.000000, 1.000000]
schema_version: 1
shape:
  dimensions_m: [0.040000, 0.040000, 0.040000]
  kind: box
type_id: block_cube_40
"""
EXPECTED_HASH = "576b66a6df9caa1fdbb7ce7cda04ece97cab59c9069383ff0e30a46863c9a7c4"


def reference_definition():
    """§6 の入力例に支持面別の解決値を加えた、基準型式の解決済み定義。"""
    return {
        "type_id": "block_cube_40",
        "schema_version": 1,
        "definition_version": 1,
        "shape": {"kind": "box", "dimensions_m": [0.04, 0.04, 0.04]},
        "center_to_render_origin": {
            "translation_m": [0.0, 0.0, 0.0],
            "rotation_xyzw": [0.0, 0.0, 0.0, 1.0],
            "render_scale": 1.0,
        },
        "rest_posture": {"rotation_xyzw": [0.0, 0.0, 0.0, 1.0]},
        "rest_center_height": {"rule": "support_surface_normal_distance"},
        "render_asset": {"kind": "primitive"},
        "colors": {
            "red": [0.91, 0.12, 0.10],
            "green": [0.15, 0.73, 0.21],
            "blue": [0.08, 0.39, 0.98],
            "yellow": [0.97, 0.78, 0.12],
        },
        "resolved": {"rest_center_height_m": {"reference_desk": 0.02}},
    }


def reverse_keys(value):
    """すべての階層でキーの挿入順を逆にする。"""
    if isinstance(value, dict):
        return {key: reverse_keys(value[key]) for key in reversed(list(value))}
    return value


def test_reproduces_spec_reference_text_and_hash():
    definition = reference_definition()

    assert normalized_bytes(definition) == EXPECTED_TEXT.encode("utf-8")
    assert len(normalized_bytes(definition)) == 678
    assert content_hash(definition) == EXPECTED_HASH
    assert hashlib.sha256(EXPECTED_TEXT.encode("utf-8")).hexdigest() == EXPECTED_HASH


def test_matches_canonical_definition_file():
    path = REPO_ROOT / "object_definitions" / "block_cube_40.yaml"
    definition = yaml.safe_load(path.read_text(encoding="utf-8"))

    assert normalize_definition(definition) == EXPECTED_TEXT
    assert content_hash(definition) == EXPECTED_HASH


def test_spec_input_form_with_integer_render_scale():
    definition = yaml.safe_load(
        """
type_id: block_cube_40
schema_version: 1
definition_version: 1
shape:
  kind: box
  dimensions_m: [0.040000, 0.040000, 0.040000]
center_to_render_origin:
  translation_m: [0.000000, 0.000000, 0.000000]
  rotation_xyzw: [0.000000, 0.000000, 0.000000, 1.000000]
  render_scale: 1
rest_posture:
  rotation_xyzw: [0.000000, 0.000000, 0.000000, 1.000000]  # 無回転（水平支持面）
rest_center_height:
  rule: support_surface_normal_distance
render_asset:
  kind: primitive
colors:
  red:    [0.910000, 0.120000, 0.100000]
  green:  [0.150000, 0.730000, 0.210000]
  blue:   [0.080000, 0.390000, 0.980000]
  yellow: [0.970000, 0.780000, 0.120000]
resolved:
  rest_center_height_m:
    reference_desk: 0.02
"""
    )
    assert type(definition["center_to_render_origin"]["render_scale"]) is int

    assert normalize_definition(definition) == EXPECTED_TEXT


@pytest.mark.parametrize(
    ("value", "expected"),
    [
        (0.1234565, "0.123457"),
        (-0.1234565, "-0.123457"),
        (0.1234564, "0.123456"),
        (-0.0000001, "0.000000"),
        (-0.0, "0.000000"),
        (2.5, "2.500000"),
    ],
)
def test_rounding(value, expected):
    assert normalize_definition({"x": value}) == f"x: {expected}\n"


def test_key_insertion_order_does_not_matter():
    definition = reference_definition()
    reordered = reverse_keys(definition)
    assert list(reordered) != list(definition)

    assert normalize_definition(reordered) == normalize_definition(definition)


def test_string_definition_version_is_quoted():
    as_string = normalize_definition({"definition_version": "1"})
    as_integer = normalize_definition({"definition_version": 1})

    assert as_string == 'definition_version: "1"\n'
    assert as_integer == "definition_version: 1\n"


@pytest.mark.parametrize(
    ("value", "expected"),
    [
        ("with space", '"with space"'),
        ("Upper", '"Upper"'),
        ('a"b\n', '"a\\"b\\n"'),
        ("", '""'),
        ("机", '"机"'),
        ("a-b_c.1", "a-b_c.1"),
    ],
)
def test_string_quoting(value, expected):
    assert normalize_definition({"x": value}) == f"x: {expected}\n"


def test_keys_follow_string_quoting_rule():
    assert normalize_definition({"Key A": "v"}) == '"Key A": v\n'


def test_array_order_is_preserved():
    definition = {"grasp_candidates": [[0.02, 0.0, 0.0], [-0.02, 0.0, 0.0]]}

    assert normalize_definition(definition) == (
        "grasp_candidates: "
        "[[0.020000, 0.000000, 0.000000], [-0.020000, 0.000000, 0.000000]]\n"
    )


@pytest.mark.parametrize(
    "definition",
    [
        {"x": True},
        {"schema_version": True},
        {"x": float("inf")},
        {"x": float("nan")},
        {"x": None},
        {"x": [{"y": 1}]},
        {"x": {}},
        {1: "x"},
        {},
        [1, 2],
        None,
    ],
)
def test_rejects_unrepresentable_input(definition):
    with pytest.raises(ValueError):
        normalize_definition(definition)
