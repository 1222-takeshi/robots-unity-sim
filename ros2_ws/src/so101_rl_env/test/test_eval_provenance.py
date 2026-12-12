import hashlib

import pytest

from so101_rl_env.eval_provenance import (
    build_provenance,
    code_fingerprints,
    formal_qualification,
    official_outcome,
)


def test_build_provenance_preserves_values():
    values = {
        'argv': ['eval_act', '--max-tasks=2'],
        'purpose': None,
        'tasks_path': 'tasks.json',
        'tasks_sha256': None,
        'n_tasks_planned': 2,
        'dataset_root': '/data',
        'dataset_repo_id': 'pick_place_sim_v1',
        'dataset_root_explicit': False,
        'dataset_repo_id_explicit': True,
        'checkpoint': '/checkpoint',
        'code_fingerprints': {'eval_act.py': None},
        'python_version': '3.12',
        'venv_prefix': '/venv',
        'dependencies': {'lerobot': None},
        'cpu_count': None,
        'n_action_steps_config': 10,
        'n_action_steps_effective': None,
        'observation_mode': {'include_relative': True},
        'close_head_enabled': False,
        'started_utc': '2026-12-02T00:00:00+00:00',
        'ended_utc': None,
        'wall_time_s': 0.0,
        'n_results': 0,
    }
    assert build_provenance(**values) == {
        **values,
        'object_definition': None,
        'object_definition_repo_commit': None,
    }


def test_build_provenance_preserves_object_definition_fields():
    values = {
        'argv': ['eval_act'],
        'purpose': 'formal',
        'tasks_path': 'tasks.json',
        'tasks_sha256': 'a' * 64,
        'n_tasks_planned': 1,
        'dataset_root': '/data',
        'dataset_repo_id': 'pick_place_sim_v1',
        'dataset_root_explicit': False,
        'dataset_repo_id_explicit': False,
        'checkpoint': '/checkpoint',
        'code_fingerprints': {'eval_act.py': 'b' * 64},
        'python_version': '3.12',
        'venv_prefix': '/venv',
        'dependencies': {'lerobot': '0.1'},
        'cpu_count': 4,
        'n_action_steps_config': 10,
        'n_action_steps_effective': 10,
        'observation_mode': {'include_relative': False},
        'close_head_enabled': False,
        'started_utc': '2026-12-10T00:00:00+00:00',
        'ended_utc': '2026-12-10T00:01:00+00:00',
        'wall_time_s': 60.0,
        'n_results': 1,
        'object_definition': {'type_id': 'block_cube_40', 'schema_version': 1},
        'object_definition_repo_commit': 'c' * 40,
    }
    assert build_provenance(**values) == values


@pytest.fixture
def qualification_inputs():
    return {
        'registry_verification': {'ok': True, 'reasons': []},
        'max_tasks_used': False,
        'checkpoint_exists': True,
        'device_is_cpu': True,
        'results_complete': True,
    }


def test_formal_qualification_accepts_all_conditions(qualification_inputs):
    assert formal_qualification(**qualification_inputs) == {
        'qualified': True, 'reasons': [],
    }


@pytest.mark.parametrize(('condition', 'value', 'reasons'), [
    ('registry_verification',
     {'ok': False, 'reasons': ['count_mismatch', 'duplicate_rows']},
     ['registry_mismatch', 'registry:count_mismatch', 'registry:duplicate_rows']),
    ('max_tasks_used', True, ['partial_execution']),
    ('checkpoint_exists', False, ['checkpoint_missing']),
    ('device_is_cpu', False, ['device_not_cpu']),
    ('results_complete', False, ['results_incomplete']),
])
def test_formal_qualification_rejects_each_condition(
        qualification_inputs, condition, value, reasons):
    qualification_inputs[condition] = value
    assert formal_qualification(**qualification_inputs) == {
        'qualified': False, 'reasons': reasons,
    }


@pytest.mark.parametrize(('successes', 'passed'), [(42, True), (41, False)])
def test_official_outcome(successes, passed):
    assert official_outcome(successes, 50) == {
        'successes': successes, 'episodes': 50, 'pass_line': 0.83, 'pass': passed,
    }


def test_official_outcome_rejects_zero_episodes():
    with pytest.raises(ValueError):
        official_outcome(0, 0)


def test_code_fingerprints(tmp_path):
    source = tmp_path / 'source.py'
    missing = tmp_path / 'missing.py'
    contents = b'print("hello")\n'
    source.write_bytes(contents)

    assert code_fingerprints([source, str(missing)]) == {
        str(source): hashlib.sha256(contents).hexdigest(),
        str(missing): None,
    }
