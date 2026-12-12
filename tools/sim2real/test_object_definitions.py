"""対象定義の読み込み、検証、差し替え、支持面での解決を確かめる。"""
import json
import math
from itertools import product
from pathlib import Path

import pytest

from object_definitions import (
    DefinitionError, apply_overrides, load_definition, load_index,
    load_registered_definition, main, resolve_definition, rest_center_height_m,
    validate_definition,
)


DEFINITIONS_DIR = Path(__file__).resolve().parents[2] / 'object_definitions'
TYPE_ID = 'block_cube_40'


@pytest.fixture
def definition():
    return load_registered_definition(DEFINITIONS_DIR, TYPE_ID, schema_version=1,
                                      definition_version=1)


def test_resolve_registered_definition(definition):
    resolved = resolve_definition(definition, {'reference_desk': 0, 'raised': 0.1})
    assert resolved['resolved']['rest_center_height_m'] == pytest.approx({
        'reference_desk': 0.02,
        'raised': 0.12,
    })
    assert 'physical_properties' not in resolved


def test_rotated_box(definition):
    angle = math.pi / 8
    rotation = [math.sin(angle), 0, 0, math.cos(angle)]
    rotated = apply_overrides(definition, {'rest_posture': {'rotation_xyzw': rotation}})
    assert rest_center_height_m(rotated, 0) == pytest.approx(0.04 * math.sqrt(2) / 2)


def test_box_rotated_about_x_then_y(definition):
    x_angle, y_angle = math.radians(30), math.radians(60)
    sx, cx = math.sin(x_angle / 2), math.cos(x_angle / 2)
    sy, cy = math.sin(y_angle / 2), math.cos(y_angle / 2)
    rotation = [cy * sx, sy * cx, -sy * sx, cy * cx]
    rotated = apply_overrides(definition, {'rest_posture': {'rotation_xyzw': rotation}})

    sin_x, cos_x = math.sin(x_angle), math.cos(x_angle)
    sin_y, cos_y = math.sin(y_angle), math.cos(y_angle)
    rotation_x = ((1, 0, 0), (0, cos_x, -sin_x), (0, sin_x, cos_x))
    rotation_y = ((cos_y, 0, sin_y), (0, 1, 0), (-sin_y, 0, cos_y))
    half_dimensions = [dimension / 2 for dimension in definition['shape']['dimensions_m']]
    vertices = product(*[(-half, half) for half in half_dimensions])
    # 各頂点を x 軸、y 軸の順に回し、支持面法線方向の最大座標を求める。
    rotated_x_vertices = (
        [sum(axis * coord for axis, coord in zip(row, vertex)) for row in rotation_x]
        for vertex in vertices
    )
    half_height = max(sum(axis * coord for axis, coord in zip(rotation_y[2], vertex))
                      for vertex in rotated_x_vertices)
    surface_z_m = 0.1
    assert rest_center_height_m(rotated, surface_z_m) == pytest.approx(surface_z_m + half_height)


def test_resolve_preserves_unspecified_surface_and_copies_definition(definition):
    heights = definition['resolved']['rest_center_height_m']
    heights['floor'] = -0.5
    resolved = resolve_definition(definition, {'reference_desk': 0.1})
    assert resolved['resolved']['rest_center_height_m'] == pytest.approx({
        'reference_desk': 0.12,
        'floor': -0.5,
    })
    resolved['shape']['dimensions_m'][0] = 0.1
    assert definition['shape']['dimensions_m'] == [0.04, 0.04, 0.04]
    assert heights == {'reference_desk': 0.02, 'floor': -0.5}


def test_override_merges_and_copies_both_inputs(definition):
    overrides = {'colors': {'red': [0.5, 0.5, 0.5]}}
    merged = apply_overrides(definition, overrides)
    assert merged['colors'] == dict(definition['colors'], **overrides['colors'])
    merged['colors']['red'][0] = 0
    merged['colors']['blue'][0] = 0
    assert overrides['colors']['red'][0] == 0.5
    assert definition['colors']['red'][0] == 0.91
    assert definition['colors']['blue'][0] == 0.08


def test_missing_required_key(definition):
    del definition['rest_posture']
    with pytest.raises(DefinitionError, match='rest_posture'):
        validate_definition(definition)


@pytest.mark.parametrize(('path', 'value'), [
    (('extra',), 1),
    (('shape', 'extra'), 1),
    (('physical_properties',), None),
    (('center_to_render_origin', 'render_scale'), None),
    (('schema_version',), 2),
    (('schema_version',), True),
    (('definition_version',), False),
    (('shape', 'kind'), 'sphere'),
    (('colors', 'red'), [1.01, 0, 0]),
    (('rest_posture', 'rotation_xyzw'), [0, 0, 0, 2]),
    (('approach_directions',), [[0, 0, 2]]),
    (('resolved', 'extra'), 1),
    (('resolved', 'rest_center_height_m'), {'reference_desk': float('inf')}),
])
def test_invalid_definition(definition, path, value):
    parent = definition
    for key in path[:-1]:
        parent = parent[key]
    parent[path[-1]] = value
    with pytest.raises(DefinitionError, match=r'\.'.join(path)):
        validate_definition(definition)


@pytest.mark.parametrize('value', [0, -0.04, float('nan'), float('inf'), True])
def test_invalid_dimension(definition, value):
    definition['shape']['dimensions_m'][0] = value
    with pytest.raises(DefinitionError, match=r'shape\.dimensions_m\[0\]'):
        validate_definition(definition)


def test_missing_mesh_sha256(definition):
    definition['render_asset'] = {'kind': 'mesh', 'asset_id': 'cube', 'version': 1}
    with pytest.raises(DefinitionError, match=r'render_asset\.sha256'):
        validate_definition(definition)


def test_unregistered_type():
    with pytest.raises(DefinitionError, match='unknown_type'):
        load_registered_definition(DEFINITIONS_DIR, 'unknown_type')


@pytest.mark.parametrize(('field', 'value', 'message'), [
    ('path', 'object_definitions/missing.yaml', 'missing.yaml'),
    ('definition_version', 'different', 'definition_version'),
])
def test_invalid_registered_file(monkeypatch, field, value, message):
    index = load_index(DEFINITIONS_DIR / 'index.yaml')
    index['definitions'][0][field] = value
    monkeypatch.setattr('object_definitions.load_index', lambda path: index)
    with pytest.raises(DefinitionError, match=message):
        load_registered_definition(DEFINITIONS_DIR, TYPE_ID)


@pytest.mark.parametrize(('overrides', 'message'), [
    ({'shape': {'extra': 1}}, r'shape\.extra'),
    ({'physical_properties': {'mass_kg': None}}, r'physical_properties\.mass_kg'),
])
def test_invalid_overrides(definition, overrides, message):
    with pytest.raises(DefinitionError, match=message):
        apply_overrides(definition, overrides)
    assert definition == load_definition(DEFINITIONS_DIR / f'{TYPE_ID}.yaml')


def test_cli(capsys):
    assert main([str(DEFINITIONS_DIR), TYPE_ID,
                 '--surface', 'reference_desk=0', '--surface', 'raised=0.1']) == 0
    output = json.loads(capsys.readouterr().out)
    assert output['resolved']['rest_center_height_m'] == pytest.approx({
        'reference_desk': 0.02,
        'raised': 0.12,
    })
