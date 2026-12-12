import copy
import inspect

import pytest

from so101_rl_env.resource_observation_report import (
    resource_observation_report)
import so101_rl_env.shard_resource_observation as observation_module
from so101_rl_env.shard_resource_observation import (
    shard_resource_observation)
from so101_rl_env.shard_resume_plan import shard_resume_plan

# 辞書順ではない計画順。
ORDER = ['zeta', 'yankee', 'bravo', 'xray', 'alpha', 'mike']
DISCREPANCIES = (
    'reusable_shard_ids_without_completed_attempt',
    'shard_ids_with_completed_attempt_but_missing_completion',
    'shard_ids_with_completed_attempt_but_unusable_completion',
    'reusable_shard_ids_with_running_attempt',
    'shard_ids_without_attempt_and_missing_completion',
)


def _completion(shard_id):
    return {'shard_id': shard_id, 'plan_identity': 'plan',
            'item_ids': [f'item-{shard_id}'],
            'output_identity': f'output-{shard_id}'}


def _attempt(attempt_id, shard_id, outcome='completed',
             detached_state='finished', resumed=None):
    return {'attempt_id': attempt_id, 'shard_id': shard_id,
            'outcome': outcome, 'detached_state': detached_state,
            'resumed_from_attempt_id': resumed, 'render_seconds': 1.5}


def _verify(record):
    return record['shard_id'] != 'alpha'


def _inputs():
    return {
        'expected_item_ids': [f'item-{s}' for s in ORDER],
        'plan_identity': 'plan',
        'shards': [{'shard_id': s, 'item_ids': [f'item-{s}']} for s in ORDER],
        'completions': [_completion(s)
                        for s in ('alpha', 'bravo', 'yankee', 'zeta')],
        'require_item_order': True,
        'verify_output': _verify,
        'concurrency': 3,
        'render_backend': 'synthetic-backend',
        'resource_samples': [
            {'sample_id': 's1', 'vram_bytes': 30, 'ram_bytes': 80},
            {'sample_id': 's2', 'vram_bytes': None, 'ram_bytes': 120}],
        'shard_attempts': [
            _attempt('z1', 'zeta', 'oom'),
            _attempt('z2', 'zeta', resumed='z1'),
            _attempt('b1', 'bravo', 'incomplete', 'running'),
            _attempt('x1', 'xray'),
            _attempt('a1', 'alpha')],
        'state_files': [
            {'file_id': 'f1', 'shard_id': 'zeta', 'bytes': 7},
            {'file_id': 'f2', 'shard_id': 'zeta', 'bytes': 11}],
    }


def _observe(**changes):
    return shard_resource_observation(**dict(_inputs(), **changes))


def test_discrepancies_are_listed_in_plan_order():
    result = _observe()
    assert [result[key] for key in DISCREPANCIES] == [
        ['yankee', 'bravo'], ['xray'], ['alpha'], ['bravo'], ['mike']]
    assert [row['shard_id'] for row in result['shards']] == ORDER
    assert result['resources']['expected_shard_ids'] == ORDER
    assert result['shards'][0] == {
        'shard_id': 'zeta', 'item_count': 1, 'resume_status': 'reusable',
        'resume_reasons': [], 'attempt_count': 2,
        'completed_attempt_count': 1, 'running_attempt_count': 0,
        'resumed_attempt_count': 1, 'state_file_count': 2,
        'state_file_total_bytes': 18}
    assert result['shards'][2]['running_attempt_count'] == 1
    assert result['shards'][4]['resume_status'] == 'unusable'
    assert result['shards'][4]['resume_reasons'] == ['output_not_verified']


def test_missing_and_running_discrepancies_keep_plan_order():
    result = _observe(shard_attempts=[
        _attempt('m1', 'mike'),
        _attempt('x1', 'xray'),
        _attempt('b1', 'bravo', 'incomplete', 'running'),
        _attempt('z1', 'zeta', 'incomplete', 'running')], state_files=[])
    assert result[
        'shard_ids_with_completed_attempt_but_missing_completion'] == [
            'xray', 'mike']
    assert result['reusable_shard_ids_with_running_attempt'] == [
        'zeta', 'bravo']


def test_each_sub_report_is_called_exactly_once(monkeypatch):
    resume_calls = []
    resource_calls = []

    def resume_spy(**kwargs):
        resume_calls.append(kwargs)
        return shard_resume_plan(**kwargs)

    def resource_spy(**kwargs):
        resource_calls.append(kwargs)
        return resource_observation_report(**kwargs)

    monkeypatch.setattr(observation_module, 'shard_resume_plan', resume_spy)
    monkeypatch.setattr(
        observation_module, 'resource_observation_report', resource_spy)
    _observe()
    assert len(resume_calls) == 1
    assert len(resource_calls) == 1
    assert resource_calls[0]['expected_shard_ids'] == ORDER


@pytest.mark.parametrize('verified,status,key', [
    (True, 'reusable', None),
    (False, 'unusable',
     'shard_ids_with_completed_attempt_but_unusable_completion'),
])
def test_reusability_follows_the_verifier(verified, status, key):
    result = _observe(verify_output=lambda record: verified)
    assert result['shards'][0]['resume_status'] == status
    if key:
        assert result[key] == ['zeta', 'alpha']


def test_unusable_without_attempt_is_not_reported_as_missing():
    result = _observe(shard_attempts=[], verify_output=lambda record: False)
    assert result['shard_ids_without_attempt_and_missing_completion'] == [
        'xray', 'mike']


def test_sub_reports_are_passed_through_unchanged():
    inputs = _inputs()
    result = shard_resource_observation(**inputs)
    resume_keys = inspect.signature(shard_resume_plan).parameters
    resource_keys = inspect.signature(resource_observation_report).parameters
    assert result['resume'] == shard_resume_plan(
        **{key: inputs[key] for key in resume_keys})
    assert result['resources'] == resource_observation_report(
        expected_shard_ids=ORDER,
        **{key: inputs[key] for key in resource_keys
           if key != 'expected_shard_ids'})
    assert result['resources']['resource_samples']['peak_vram_bytes'] == 30
    assert result['resources']['resource_samples']['peak_ram_bytes'] == 120
    assert result['resources']['render_backend'] == 'synthetic-backend'
    assert result['resources']['concurrency'] == 3


@pytest.mark.parametrize('key,record', [
    ('shard_attempts', _attempt('u1', 'unknown')),
    ('state_files', {'file_id': 'u', 'shard_id': 'unknown', 'bytes': 1}),
])
def test_resource_records_outside_the_plan_are_rejected(key, record):
    with pytest.raises(ValueError, match='unknown'):
        _observe(**{key: [record]})


def test_orphan_completion_is_listed_rather_than_rejected():
    result = _observe(completions=[_completion('unknown')])
    assert result['resume']['orphan_completion_shard_ids'] == ['unknown']
    assert [row['shard_id'] for row in result['shards']] == ORDER


@pytest.mark.parametrize('changes', [
    {'expected_item_ids': ['item-zeta'] * 2},
    {'concurrency': 0},
    {'resource_samples': [{'sample_id': 's'}]},
    {'verify_output': lambda record: 1},
])
def test_existing_validation_errors_propagate(changes):
    with pytest.raises(ValueError):
        _observe(**changes)


def test_verifier_runs_once_per_candidate_even_if_resources_are_invalid():
    calls = []

    def verify(record):
        calls.append(record['shard_id'])
        return True

    _observe(verify_output=verify)
    assert calls == ['zeta', 'yankee', 'bravo', 'alpha']
    calls.clear()
    with pytest.raises(ValueError):
        _observe(verify_output=verify, concurrency=0)
    # 資源側の失敗より前の副作用は残る。
    assert calls == ['zeta', 'yankee', 'bravo', 'alpha']


def test_empty_plan():
    result = _observe(expected_item_ids=[], shards=[], completions=[],
                      resource_samples=[], shard_attempts=[], state_files=[])
    assert result['shards'] == []
    assert all(result[key] == [] for key in DISCREPANCIES)
    assert result['resources']['resource_samples']['peak_ram_bytes'] is None


def test_every_argument_is_keyword_only_without_default():
    parameters = inspect.signature(shard_resource_observation).parameters
    assert set(parameters) == set(_inputs())
    for parameter in parameters.values():
        assert parameter.kind is inspect.Parameter.KEYWORD_ONLY
        assert parameter.default is inspect.Parameter.empty


def test_result_has_only_observations_and_no_verdict():
    result = _observe()
    assert set(result) == {
        'schema_version', 'resume', 'resources', 'shards', *DISCREPANCIES}
    assert result['schema_version'] == 1


def test_inputs_are_not_mutated_and_rows_do_not_alias_reports():
    inputs = _inputs()
    before = copy.deepcopy(inputs)
    result = shard_resource_observation(**inputs)
    assert inputs == before
    reports = copy.deepcopy((result['resume'], result['resources']))
    for row in result['shards']:
        row['resume_reasons'].append('changed')
        row.clear()
    for key in DISCREPANCIES:
        result[key].append('changed')
    assert (result['resume'], result['resources']) == reports
    assert inputs == before
