"""環境を動かさず、合成した辞書で記録集合の生観測を検査する。"""

from copy import deepcopy

import pytest

from so101_rl_env.rollout_image_store import _record_sha256
from so101_rl_env.rollout_record import validate_record
from so101_rl_env.rollout_record_set_report import report_rollout_record_set

FP_A = 'a' * 64
FP_B = 'b' * 64


def _state(steps=0):
    return dict(q=[0, 0, 0, 0, 0, 0.79], object_pos=[0.25, 0.05, 0.02],
                grasp_offset=[0.001, 0, 0], attached=False, lift_achieved=False,
                released=False, steps=steps, lift_streak=0)


def _row(index, observation, post_action, *, last):
    return dict(step=index, observation_image_ref=observation,
                post_action_image_ref=post_action, distance_before_m=0.125,
                distance_after_m=0.125, action_before_gate=[0, 0, 0, 0, 0, 0.03],
                applied_action=[0, 0, 0, 0, 0, 0.03], gate_suppressed=False,
                discarded_chunk_actions=0, grasp_event=False, release_event=False,
                attachment_transition='unchanged', state_after=_state(index + 1),
                terminated=False, truncated=last)


def _record(task_id='task-001', *, fingerprint=FP_A, images=(('observation.png', None),)):
    """images は step ごとの (観測参照, 行動直後参照または None)。"""
    count = len(images)
    rows = [_row(index, observation, post_action, last=index == count - 1)
            for index, (observation, post_action) in enumerate(images)]
    return dict(
        schema_version=1, task_id=task_id, task_fingerprint=fingerprint,
        object_provenance={'sha256': 'c' * 64}, provenance={'seed': 7},
        gate_profile=dict(profile_label='暫定プロファイル', close_gate_radius_m=0.04,
                          gate_discard_chunk=False),
        initial_state=_state(), steps=rows, first_attachment_step=None,
        terminal=dict(success=False, failure_stage='grasp', steps=count, lift_achieved=False,
                      object_pos=[0.25, 0.05, 0.02], placed_distance_m=None))


def _report(records, expected_task_ids=('task-001',)):
    return report_rollout_record_set(records, expected_task_ids=expected_task_ids)


def test_empty_records_report_every_expected_id_as_missing():
    assert _report([], ['b', 'a']) == dict(
        schema_version=1, record_count=0, expected_task_ids=['b', 'a'], records=[],
        task_ids=dict(observed_task_ids=[], missing_expected_task_ids=['b', 'a'],
                      unexpected_task_ids=[], duplicate_task_ids=[],
                      task_ids_with_multiple_task_fingerprints=[]),
        fingerprints=dict(duplicate_record_sha256=[], shared_task_fingerprints=[]),
        image_references=dict(
            distinct_image_ref_count=0, image_occurrence_count=0,
            observation_occurrence_count=0, post_action_occurrence_count=0,
            null_post_action_count=0, cross_record_image_refs=[]))


def test_missing_and_unexpected_ids_keep_their_orders():
    records = [_record(task_id) for task_id in ('z', 'b', 'y', 'z')]
    result = _report(records, ['d', 'b', 'c'])
    assert result['expected_task_ids'] == ['d', 'b', 'c']
    assert [item['task_id'] for item in result['records']] == ['z', 'b', 'y', 'z']
    assert [item['input_index'] for item in result['records']] == [0, 1, 2, 3]
    assert result['task_ids']['observed_task_ids'] == ['z', 'b', 'y']
    assert result['task_ids']['missing_expected_task_ids'] == ['d', 'c']
    assert result['task_ids']['unexpected_task_ids'] == ['z', 'y']


def test_duplicate_ids_with_same_and_different_task_fingerprints():
    records = [
        _record('mixed', fingerprint=FP_B),
        _record('same', images=(('1.png', None),)),
        _record('mixed', fingerprint=FP_A),
        _record('same', images=(('2.png', None),)),
        _record('mixed', fingerprint=FP_B),
    ]
    task_ids = _report(records, ['same', 'mixed'])['task_ids']
    assert task_ids['duplicate_task_ids'] == [
        dict(task_id='mixed', input_indices=[0, 2, 4]),
        dict(task_id='same', input_indices=[1, 3]),
    ]
    assert task_ids['task_ids_with_multiple_task_fingerprints'] == [
        dict(task_id='mixed', task_fingerprints=[FP_B, FP_A], input_indices=[0, 2, 4]),
    ]


def test_identical_records_share_record_sha256_and_task_fingerprint():
    result = _report([_record(), _record()])
    digest = result['records'][0]['record_sha256']
    assert result['fingerprints'] == dict(
        duplicate_record_sha256=[dict(record_sha256=digest, input_indices=[0, 1],
                                      task_ids=['task-001', 'task-001'])],
        shared_task_fingerprints=[dict(task_fingerprint=FP_A, input_indices=[0, 1],
                                       task_ids=['task-001', 'task-001'])])


def test_different_ids_sharing_task_fingerprints_are_sorted_by_fingerprint():
    records = [_record('d', fingerprint=FP_B), _record('c'),
               _record('b', fingerprint=FP_B), _record('a')]
    result = _report(records, ['a', 'b', 'c', 'd'])
    assert result['fingerprints'] == dict(
        duplicate_record_sha256=[],
        shared_task_fingerprints=[
            dict(task_fingerprint=FP_A, input_indices=[1, 3], task_ids=['c', 'a']),
            dict(task_fingerprint=FP_B, input_indices=[0, 2], task_ids=['d', 'b']),
        ])
    assert result['task_ids']['task_ids_with_multiple_task_fingerprints'] == []


def test_duplicate_record_sha256_groups_are_sorted():
    records = [_record('a'), _record('b'), _record('b'), _record('a')]
    groups = _report(records, ['a', 'b'])['fingerprints']['duplicate_record_sha256']
    digests = [group['record_sha256'] for group in groups]
    assert len(digests) == 2
    assert digests == sorted(digests)
    assert sorted(group['input_indices'] for group in groups) == [[0, 3], [1, 2]]


def test_references_shared_within_a_record():
    record = _record(images=(('s.png', 's.png'), ('b.png', None), ('s.png', 'b.png'),
                             ('a.png', None)))
    item, = _report([record])['records']
    assert item['step_count'] == 4
    assert item['null_post_action_steps'] == [1, 3]
    assert item['distinct_image_ref_count'] == 3
    assert item['image_occurrence_count'] == 6
    assert item['image_references'] == [
        dict(image_ref='a.png', occurrences=[dict(step=3, kind='observation')]),
        dict(image_ref='b.png', occurrences=[dict(step=1, kind='observation'),
                                             dict(step=2, kind='post_action')]),
        dict(image_ref='s.png', occurrences=[dict(step=0, kind='observation'),
                                             dict(step=0, kind='post_action'),
                                             dict(step=2, kind='observation')]),
    ]


def test_only_references_reused_across_records_are_cross_record():
    records = [
        _record('a', images=(('z.png', 'local.png'), ('local.png', 'm.png'))),
        _record('b', images=(('m.png', None),)),
        _record('a', images=(('z.png', 'z.png'),)),
    ]
    images = _report(records, ['a', 'b'])['image_references']

    def _found(input_index, task_id, step, kind):
        return dict(input_index=input_index, task_id=task_id, step=step, kind=kind)

    assert images == dict(
        distinct_image_ref_count=3, image_occurrence_count=7,
        observation_occurrence_count=4, post_action_occurrence_count=3,
        null_post_action_count=1,
        cross_record_image_refs=[
            dict(image_ref='m.png', input_indices=[0, 1],
                 occurrences=[_found(0, 'a', 1, 'post_action'),
                              _found(1, 'b', 0, 'observation')]),
            dict(image_ref='z.png', input_indices=[0, 2],
                 occurrences=[_found(0, 'a', 0, 'observation'),
                              _found(2, 'a', 0, 'observation'),
                              _found(2, 'a', 0, 'post_action')]),
        ])


def test_record_sha256_matches_image_store_definition():
    record = _record()
    item, = _report([record])['records']
    assert item['record_sha256'] == _record_sha256(validate_record(record))


def test_propagates_record_validation_error():
    broken = _record()
    broken['steps'][0]['step'] = 1
    with pytest.raises(ValueError, match='step が連番'):
        _report([_record(), broken])


@pytest.mark.parametrize('expected', [[], (), ['a', 'a'], [''], [' \t'], [1], 'a', None])
def test_rejects_invalid_expected_ids(expected):
    with pytest.raises(ValueError, match='expected_task_ids'):
        _report([], expected)


@pytest.mark.parametrize('records', [None, 'records', {}, _record(), iter([])])
def test_rejects_non_sequence_records(records):
    with pytest.raises(ValueError, match='records'):
        _report(records)


def test_expected_task_ids_is_required():
    with pytest.raises(TypeError, match='expected_task_ids'):
        report_rollout_record_set([])


def _keys(value):
    """入れ子の辞書と配列にある全キーを返す。"""
    if isinstance(value, dict):
        return set(value).union(*(_keys(item) for item in value.values()))
    if isinstance(value, list):
        return set().union(*(_keys(item) for item in value))
    return set()


def test_inputs_are_not_mutated_and_output_has_no_judgement_keys():
    records = [_record(images=(('a.png', 'a.png'),)), _record(images=(('a.png', None),)),
               _record(fingerprint=FP_B)]
    expected = ['task-001', 'task-002']
    original = deepcopy((records, expected))
    result = _report(records, expected)
    assert (records, expected) == original
    assert result['expected_task_ids'] is not expected
    forbidden = {'valid', 'is_valid', 'ok', 'complete', 'completed', 'pass', 'passed',
                 'success', 'status', 'verdict', 'registrable', 'accepted'}
    assert not _keys(result) & forbidden


def test_accepts_tuple_inputs():
    records = (_record('a'), _record('b'))
    result = _report(records, ('a', 'b'))
    assert result == _report(list(records), ['a', 'b'])
    assert result['record_count'] == 2
    assert result['expected_task_ids'] == ['a', 'b']
