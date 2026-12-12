from copy import deepcopy
import fcntl
from hashlib import sha256
import inspect
import json
from unittest.mock import Mock

import pytest

from so101_rl_env import detached_run
from so101_rl_env import detached_shard_resource_observation as observation
from so101_rl_env.detached_shard_resource_observation import (
    detached_shard_resource_observation as observe,
)

ORDER = ['zeta', 'alpha']
DATA = b'synthetic\x00state'
DISCREPANCIES = {
    'reusable_shard_ids_without_completed_attempt',
    'shard_ids_with_completed_attempt_but_missing_completion',
    'shard_ids_with_completed_attempt_but_unusable_completion',
    'reusable_shard_ids_with_running_attempt',
    'shard_ids_without_attempt_and_missing_completion',
}


def _attempt(tmp_path, shard_id, outcome):
    output_dir = tmp_path / shard_id
    output_dir.mkdir()
    # 両方を終了記録にし、実行中の観測にはロックの保持が必要な形にする。
    (output_dir / detached_run.RUN_RECORD).write_text(
        json.dumps({'state': 'finished'}), encoding='utf-8')
    return dict(attempt_id=shard_id, shard_id=shard_id, outcome=outcome,
                resumed_from_attempt_id=None, render_seconds=None,
                output_dir=output_dir)


@pytest.fixture
def inputs(tmp_path):
    path = tmp_path / 'state'
    path.write_bytes(DATA)
    return dict(
        expected_item_ids=ORDER.copy(), plan_identity='plan',
        shards=[dict(shard_id=s, item_ids=[s]) for s in ORDER],
        completions=[
            dict(shard_id=s, item_ids=[s], plan_identity='plan',
                 output_identity='output') for s in ('zeta', 'orphan')],
        require_item_order=True, verify_output=lambda record: True,
        concurrency=1, render_backend='synthetic-backend', resource_samples=[],
        attempts=[_attempt(tmp_path, 'alpha', 'completed'),
                  _attempt(tmp_path, 'zeta', 'incomplete')],
        state_files=[dict(file_id='state', shard_id='zeta', path=path)],
    )


def test_cross_observations_use_entities_in_plan_order(inputs, monkeypatch):
    resume = Mock(wraps=observation.shard_resume_plan)
    source = observation.detached_resource_observation
    reports = []

    def detached(**kwargs):
        reports.append(source(**kwargs))
        return reports[-1]

    detached_spy = Mock(wraps=detached)
    monkeypatch.setattr(observation, 'shard_resume_plan', resume)
    monkeypatch.setattr(observation, 'detached_resource_observation',
                        detached_spy)
    before = deepcopy(inputs)
    lock_path = inputs['attempts'][1]['output_dir'] / detached_run.LAUNCH_LOCK
    with lock_path.open('a') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        result = observe(**inputs)

    assert inputs == before
    resume.assert_called_once()
    detached_spy.assert_called_once()
    assert detached_spy.call_args.kwargs['expected_shard_ids'] == ORDER
    assert set(result) == {
        'schema_version', 'shard_resources', 'detached', 'state_file_entities'}
    assert result['schema_version'] == 1
    for key in ('detached', 'state_file_entities'):
        assert result[key] is reports[0][key]
    assert [r['observed'] for r in result['detached']] == [
        'finished', 'running']
    assert result['state_file_entities'] == [
        dict(file_id='state', shard_id='zeta', size_bytes=len(DATA),
             sha256=sha256(DATA).hexdigest())]

    cross = result['shard_resources']
    assert set(cross) == {
        'schema_version', 'resume', 'resources', 'shards', *DISCREPANCIES}
    assert cross['resources'] is reports[0]['resources']
    assert [row['shard_id'] for row in cross['shards']] == ORDER
    assert cross['shards'][0]['state_file_total_bytes'] == len(DATA)
    assert cross['reusable_shard_ids_with_running_attempt'] == ['zeta']
    key = 'shard_ids_with_completed_attempt_but_missing_completion'
    assert cross[key] == ['alpha']
    assert cross['resume']['orphan_completion_shard_ids'] == ['orphan']


def test_reobservation_reflects_released_lock_and_changed_bytes(inputs):
    lock_path = inputs['attempts'][1]['output_dir'] / detached_run.LAUNCH_LOCK
    key = 'reusable_shard_ids_with_running_attempt'
    with lock_path.open('a') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        before = observe(**inputs)
    assert before['shard_resources'][key] == ['zeta']

    changed = DATA.upper()
    inputs['state_files'][0]['path'].write_bytes(changed)
    after = observe(**inputs)
    assert after['shard_resources'][key] == []
    entity = after['state_file_entities'][0]
    assert entity['sha256'] == sha256(changed).hexdigest()
    assert entity['sha256'] != before['state_file_entities'][0]['sha256']


@pytest.mark.parametrize('records,extra', [
    ('attempts', {'detached_state': 'finished'}),
    ('state_files', {'bytes': 1}),
])
def test_declared_entity_values_are_rejected(inputs, records, extra):
    inputs[records][0].update(extra)
    with pytest.raises(ValueError, match=records):
        observe(**inputs)


@pytest.mark.parametrize('records,key,value', [
    ('attempts', 'detached_state', 'finished'),
    ('state_files', 'bytes', 1),
])
def test_dict_subclasses_cannot_hide_declared_entity_values(
        inputs, records, key, value):
    class HiddenKeyDict(dict):
        def __iter__(self):
            return (name for name in super().__iter__() if name != key)

    row = inputs[records][0]
    disguised = HiddenKeyDict(row, **{key: value})
    assert set(disguised) == set(row)
    inputs[records][0] = disguised
    with pytest.raises(ValueError, match=records):
        observe(**inputs)


@pytest.mark.parametrize('records', ['attempts', 'state_files'])
def test_out_of_plan_resource_records_are_rejected(inputs, records):
    inputs[records][0]['shard_id'] = 'outside-plan'
    with pytest.raises(ValueError, match='outside-plan'):
        observe(**inputs)


def test_verifier_side_effect_survives_detached_read_failure(inputs):
    calls = []

    def verify(record):
        calls.append(record['shard_id'])
        return True

    output_dir = inputs['attempts'][0]['output_dir']
    (output_dir / detached_run.RUN_RECORD).unlink()
    with pytest.raises(ValueError, match='attempt_id'):
        observe(**dict(inputs, verify_output=verify))
    assert calls == ['zeta']


def test_empty_plan(inputs):
    for key in ('expected_item_ids', 'shards', 'completions',
                'attempts', 'state_files'):
        inputs[key] = []
    result = observe(**inputs)
    assert result['detached'] == result['state_file_entities'] == []
    cross = result['shard_resources']
    assert cross['resources']['expected_shard_ids'] == cross['shards'] == []
    assert all(cross[key] == [] for key in DISCREPANCIES)


def test_signature(inputs):
    parameters = inspect.signature(observe).parameters
    assert set(parameters) == set(inputs)
    assert all(p.kind is p.KEYWORD_ONLY and p.default is p.empty
               for p in parameters.values())
