import copy
import math

import pytest

from so101_rl_env.resource_observation_report import (
    resource_observation_report)


def _attempt(attempt_id, shard_id, outcome='completed',
             detached_state='finished', resumed=None, render=1.5):
    return {'attempt_id': attempt_id, 'shard_id': shard_id,
            'outcome': outcome, 'detached_state': detached_state,
            'resumed_from_attempt_id': resumed, 'render_seconds': render}


def _inputs():
    return {
        'concurrency': 2, 'render_backend': 'synthetic-backend',
        'expected_shard_ids': ['a', 'b', 'c'],
        'resource_samples': [
            {'sample_id': 's1', 'vram_bytes': 10, 'ram_bytes': 100},
            {'sample_id': 's2', 'vram_bytes': 30, 'ram_bytes': 80},
            {'sample_id': 's3', 'vram_bytes': None, 'ram_bytes': 120}],
        'shard_attempts': [
            _attempt('a1', 'a', 'oom', render=None),
            _attempt('a2', 'a', resumed='a1', render=2.0),
            _attempt('b1', 'b', 'abnormal_exit', 'supervisor_gone',
                     render=0.5)],
        'state_files': [
            {'file_id': 'f1', 'shard_id': 'a', 'bytes': 7},
            {'file_id': 'f2', 'shard_id': 'a', 'bytes': 11},
            {'file_id': 'f3', 'shard_id': 'b', 'bytes': 5}],
    }


def test_reports_raw_peaks_counts_sizes_and_times_without_a_verdict():
    report = resource_observation_report(**_inputs())
    assert (report['concurrency'], report['render_backend']) == (
        2, 'synthetic-backend')
    assert report['resource_samples'] == {
        'count': 3, 'vram_recorded_count': 2,
        'peak_vram_bytes': 30, 'peak_ram_bytes': 120}
    assert report['attempts']['outcome_counts'] == {
        'completed': 1, 'oom': 1, 'abnormal_exit': 1, 'incomplete': 0}
    assert report['attempts']['detached_state_counts'] == {
        'running': 0, 'finished': 2, 'supervisor_gone': 1}
    assert report['attempts']['resumed_attempt_count'] == 1
    assert report['attempts']['render'] == {
        'recorded_count': 2, 'total_seconds': 2.5, 'max_seconds': 2.0}
    assert report['state_files'] == {
        'count': 3, 'total_bytes': 23, 'max_bytes': 11}
    assert report['missing_shard_ids'] == ['c']
    assert report['shard_ids_without_completed_attempt'] == ['b', 'c']
    assert report['shards'][0]['attempt_ids'] == ['a1', 'a2']
    assert report['shards'][0]['state_file_total_bytes'] == 18
    assert not {'verdict', 'passed', 'threshold'} & set(report)


def test_unmeasured_resources_stay_none_rather_than_zero():
    inputs = _inputs()
    inputs.update(resource_samples=[], shard_attempts=[], state_files=[])
    report = resource_observation_report(**inputs)
    assert report['resource_samples']['peak_vram_bytes'] is None
    assert report['resource_samples']['peak_ram_bytes'] is None
    assert report['state_files']['max_bytes'] is None
    assert report['attempts']['render'] == {
        'recorded_count': 0, 'total_seconds': 0.0, 'max_seconds': None}
    assert report['missing_shard_ids'] == ['a', 'b', 'c']
    inputs['resource_samples'] = [
        {'sample_id': 's', 'vram_bytes': None, 'ram_bytes': 0}]
    report = resource_observation_report(**inputs)
    assert report['resource_samples']['peak_vram_bytes'] is None
    assert report['resource_samples']['peak_ram_bytes'] == 0


@pytest.mark.parametrize('key', sorted(_inputs()))
def test_every_condition_and_record_set_must_be_explicit(key):
    inputs = _inputs()
    del inputs[key]
    with pytest.raises(TypeError):
        resource_observation_report(**inputs)


def _mutated(change):
    inputs = copy.deepcopy(_inputs())
    change(inputs)
    return inputs


@pytest.mark.parametrize('change', [
    lambda i: i.update(concurrency=0),
    lambda i: i.update(concurrency=True),
    lambda i: i.update(concurrency=2.0),
    lambda i: i.update(render_backend=' '),
    lambda i: i.update(expected_shard_ids='ab'),
    lambda i: i.update(expected_shard_ids=['a', 'a']),
    lambda i: i['resource_samples'].append(dict(i['resource_samples'][0])),
    lambda i: i['resource_samples'][0].update(ram_bytes=-1),
    lambda i: i['resource_samples'][0].update(vram_bytes=True),
    lambda i: i['resource_samples'][0].update(extra=1),
    lambda i: i['resource_samples'][0].pop('ram_bytes'),
    lambda i: i['shard_attempts'].append(dict(i['shard_attempts'][0])),
    lambda i: i['shard_attempts'][0].update(shard_id='unexpected'),
    lambda i: i['shard_attempts'][0].update(outcome='failed'),
    lambda i: i['shard_attempts'][0].update(detached_state='done'),
    lambda i: i['shard_attempts'][0].update(render_seconds=math.inf),
    lambda i: i['shard_attempts'][0].update(render_seconds=math.nan),
    lambda i: i['shard_attempts'][0].update(render_seconds=-0.1),
    lambda i: i['shard_attempts'][0].update(render_seconds=True),
    lambda i: i['shard_attempts'][0].update(
        resumed_from_attempt_id='a1'),
    lambda i: i['shard_attempts'][1].update(
        resumed_from_attempt_id='missing'),
    lambda i: i['shard_attempts'][2].update(
        resumed_from_attempt_id='a1'),
    lambda i: i.update(shard_attempts=list(reversed(i['shard_attempts']))),
    lambda i: i['state_files'].append(dict(i['state_files'][0])),
    lambda i: i['state_files'][0].update(shard_id='unexpected'),
    lambda i: i['state_files'][0].update(bytes=1.5),
    lambda i: i['shard_attempts'][0].update(shard_id=[]),
    lambda i: i['state_files'][0].update(shard_id=[]),
    lambda i: i['shard_attempts'][1].update(resumed_from_attempt_id={}),
    lambda i: i['shard_attempts'][0].update(render_seconds=10 ** 400),
    lambda i: i['shard_attempts'][0].update(render_seconds=2 ** 53 + 1),
    lambda i: [r.update(render_seconds=1e308)
               for r in i['shard_attempts'][:2]],
])
def test_structurally_invalid_records_are_rejected(change):
    with pytest.raises(ValueError):
        resource_observation_report(**_mutated(change))


def test_inputs_are_not_mutated():
    inputs = _inputs()
    before = copy.deepcopy(inputs)
    resource_observation_report(**inputs)
    assert inputs == before
