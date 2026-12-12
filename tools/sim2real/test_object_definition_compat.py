import ast
from copy import deepcopy
from hashlib import sha256
import json
import math
from pathlib import Path

import pytest

from normalize_object_definition import _format_real, content_hash
from object_definition_compat import (
    DEFINITION_IDENTITY_KEYS,
    LEGACY_OBJECT_REFERENCE,
    current_path_values,
    legacy_object_reference,
    load_legacy_definition,
    main,
    provenance_record,
    resolve_task_reference,
    round_for_task_row,
    task_row_reference,
)
from object_definitions import DefinitionError


REPO_ROOT = Path(__file__).resolve().parents[2]
DEFINITIONS_DIR = REPO_ROOT / 'object_definitions'
LEGACY_HASH = '576b66a6df9caa1fdbb7ce7cda04ece97cab59c9069383ff0e30a46863c9a7c4'
LEGACY_ROW = {'color': 'red', 'block_pos': [0.1, 0.2, 0.02]}
EXPLICIT_REFERENCE = {'type_id': 'block_cube_40', 'schema_version': 1, 'definition_version': 1}


def test_legacy_reference():
    assert LEGACY_OBJECT_REFERENCE == {
        **EXPLICIT_REFERENCE,
        'normalized_text_sha256': LEGACY_HASH,
        'repository': '1222-takeshi/robots-unity-sim-public',
        'index_path': 'object_definitions/index.yaml',
    }
    reference = legacy_object_reference()
    assert reference == LEGACY_OBJECT_REFERENCE
    assert reference is not LEGACY_OBJECT_REFERENCE


def test_task_row_reference():
    assert task_row_reference(LEGACY_ROW) is None
    assert task_row_reference({**LEGACY_ROW, **EXPLICIT_REFERENCE}) == EXPLICIT_REFERENCE
    reference = {**EXPLICIT_REFERENCE, 'normalized_text_sha256': LEGACY_HASH}
    assert task_row_reference(reference) == reference


@pytest.mark.parametrize('key', DEFINITION_IDENTITY_KEYS)
def test_partial_task_row_reference(key):
    with pytest.raises(DefinitionError):
        task_row_reference({key: EXPLICIT_REFERENCE[key]})


@pytest.mark.parametrize('digest', [LEGACY_HASH, '0' * 64])
def test_hash_only_task_row_reference(digest):
    row = {'normalized_text_sha256': digest}
    with pytest.raises(DefinitionError, match='type_id、schema_version、definition_version'):
        task_row_reference(row)
    with pytest.raises(DefinitionError, match='type_id、schema_version、definition_version'):
        resolve_task_reference(row, DEFINITIONS_DIR)


@pytest.mark.parametrize(('key', 'value'), [
    ('type_id', ''),
    ('type_id', 1),
    ('schema_version', True),
    ('schema_version', '1'),
    ('definition_version', True),
    ('definition_version', 1.0),
    ('definition_version', ''),
    ('normalized_text_sha256', None),
    ('normalized_text_sha256', 'a' * 63),
    ('normalized_text_sha256', 'g' * 64),
])
def test_invalid_task_row_reference(key, value):
    with pytest.raises(DefinitionError):
        task_row_reference({**EXPLICIT_REFERENCE, key: value})


def test_task_row_must_be_a_dict():
    with pytest.raises(DefinitionError):
        task_row_reference([])


def test_load_legacy_definition():
    definition = load_legacy_definition(DEFINITIONS_DIR)
    assert content_hash(definition) == LEGACY_HASH
    assert definition['resolved']['rest_center_height_m']['reference_desk'] == 0.02


def test_resolve_legacy_task_row_preserves_input():
    row = deepcopy(LEGACY_ROW)
    before = deepcopy(row)
    fingerprint = sha256(json.dumps(row).encode('utf-8')).hexdigest()
    resolved = resolve_task_reference(row, DEFINITIONS_DIR)
    assert row == before
    assert sha256(json.dumps(row).encode('utf-8')).hexdigest() == fingerprint
    assert resolved['reference'] == LEGACY_OBJECT_REFERENCE


def test_resolve_explicit_task_row():
    row = EXPLICIT_REFERENCE.copy()
    resolved = resolve_task_reference(row, DEFINITIONS_DIR)
    assert row == EXPLICIT_REFERENCE
    assert resolved['reference'] == {**EXPLICIT_REFERENCE, 'normalized_text_sha256': LEGACY_HASH}
    assert content_hash(resolved['definition']) == LEGACY_HASH


def test_resolve_task_row_rejects_hash_mismatch():
    row = {**EXPLICIT_REFERENCE, 'normalized_text_sha256': '0' * 64}
    with pytest.raises(DefinitionError, match='normalized_text_sha256'):
        resolve_task_reference(row, DEFINITIONS_DIR)


def test_current_path_values_match_pickplace(monkeypatch):
    pytest.importorskip('numpy')
    src = REPO_ROOT / 'ros2_ws' / 'src'
    monkeypatch.syspath_prepend(str(src / 'so101_rl_env'))
    monkeypatch.syspath_prepend(str(src))
    from so101_rl_env.pickplace import BLOCK_REST_Z, ZONES

    values = current_path_values(load_legacy_definition(DEFINITIONS_DIR))
    assert values['rest_center_height_m']['reference_desk'] == BLOCK_REST_Z
    assert values['render_box_half_extents_m'] == [BLOCK_REST_Z] * 3
    assert all(center[2] == BLOCK_REST_Z for center in ZONES.values())


def test_current_path_colors_match_render_palette():
    renderer = REPO_ROOT / 'ros2_ws' / 'src' / 'so101_rl_env' / 'so101_rl_env' / 'render_episode.py'
    module = ast.parse(renderer.read_text(encoding='utf-8'))
    palette = next(
        ast.literal_eval(node.value)
        for node in module.body
        if isinstance(node, ast.Assign)
        and any(isinstance(target, ast.Name) and target.id == 'PALETTE' for target in node.targets)
    )
    values = current_path_values(load_legacy_definition(DEFINITIONS_DIR))
    assert values['colors'] == {color: list(rgb) for color, rgb in palette.items()}


def test_current_path_values_require_resolved_definition():
    definition = load_legacy_definition(DEFINITIONS_DIR)
    del definition['resolved']
    with pytest.raises(DefinitionError, match='resolved'):
        current_path_values(definition)


@pytest.mark.parametrize('value', [
    0.02, 0.26, 1.0, 0.1234565, -0.1234565, 0.0000005, -0.0000004, -0.0, 0.1234564,
])
def test_round_for_task_row_matches_normalization(value):
    assert round_for_task_row(value) == float(_format_real(value))


def test_round_for_task_row_ties_and_zero():
    assert round_for_task_row(0.1234565) == 0.123457
    assert round_for_task_row(-0.1234565) == -0.123457
    zero = round_for_task_row(-0.0000004)
    assert zero == 0.0
    assert math.copysign(1.0, zero) == 1.0
    assert json.dumps(zero) == '0.0'


@pytest.mark.parametrize('value', [math.nan, math.inf, -math.inf])
def test_round_for_task_row_requires_finite_value(value):
    with pytest.raises(DefinitionError):
        round_for_task_row(value)


def test_provenance_record():
    provenance = provenance_record(legacy_object_reference())
    assert provenance == {'object_definition': LEGACY_OBJECT_REFERENCE}
    assert len(provenance['object_definition']['normalized_text_sha256']) == 64


def test_provenance_record_preserves_ledger_entry():
    entry = {'sha256': 'a' * 64, 'path': 'tasks.json'}
    before = entry.copy()
    entry.update(provenance_record(legacy_object_reference()))
    assert entry == {**before, 'object_definition': LEGACY_OBJECT_REFERENCE}


def test_provenance_record_requires_hash():
    with pytest.raises(DefinitionError, match='normalized_text_sha256'):
        provenance_record(EXPLICIT_REFERENCE)


def test_cli(capsys):
    assert main([str(DEFINITIONS_DIR)]) == 0
    result = json.loads(capsys.readouterr().out)
    assert result['legacy_reference'] == LEGACY_OBJECT_REFERENCE
    assert result['provenance'] == {'object_definition': LEGACY_OBJECT_REFERENCE}
    assert result['current_path_values']['render_box_half_extents_m'] == [0.02] * 3


@pytest.mark.parametrize('explicit', [[], [EXPLICIT_REFERENCE]])
def test_cli_tasks(capsys, tmp_path, explicit):
    path = tmp_path / 'tasks.json'
    contents = json.dumps({'tasks': [LEGACY_ROW, LEGACY_ROW, *explicit]})
    path.write_text(contents, encoding='utf-8')
    assert main([str(DEFINITIONS_DIR), '--tasks', str(path)]) == 0
    result = json.loads(capsys.readouterr().out)
    assert result['task_rows'] == {'total': 2 + len(explicit), 'legacy': 2, 'explicit': len(explicit)}
    assert path.read_text(encoding='utf-8') == contents
