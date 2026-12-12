"""環境を動かさず、合成した辞書で軌跡特徴と集計を検査する。"""

from copy import deepcopy

import pytest

from so101_rl_env.rollout_trace_feature_report import report_rollout_trace_features

RADIUS = 0.125
OFFSET = 0.25


def _state(steps=0, *, grip=0.79, attached=False, released=False, lifted=False):
    return dict(q=[1 / 3, 0, 0, 0, 0, grip], object_pos=[0.25, 0.05, 0.02],
                grasp_offset=[0.001, 0, 0], attached=attached, lift_achieved=lifted,
                released=released, steps=steps, lift_streak=0)


def _row(state, before, after, *, transition='unchanged', grasp=False, truncated=False):
    release = transition == 'detached'
    return dict(step=state['steps'] - 1, observation_image_ref='observation.png',
                post_action_image_ref=None, distance_before_m=before, distance_after_m=after,
                action_before_gate=[0, 0, 0, 0, 0, 0.03], applied_action=[0, 0, 0, 0, 0, 0.03],
                gate_suppressed=False, discarded_chunk_actions=0, grasp_event=grasp,
                release_event=release, attachment_transition=transition, state_after=state,
                terminated=release, truncated=truncated)


def _record(distances, *, task_id='task-001', attach=None, lift=None, release=False, grasps=()):
    """distances は各時点の距離。attach/lift はステップ番号、release は最終行で解放する。"""
    count = len(distances) - 1
    rows = []
    for index in range(count):
        last = index == count - 1
        released = release and last
        attached = attach is not None and index >= attach and not released
        lifted = lift is not None and index >= lift
        transition = 'detached' if released else 'attached' if index == attach else 'unchanged'
        state = _state(index + 1, attached=attached, released=released, lifted=lifted)
        rows.append(_row(state, distances[index], distances[index + 1], transition=transition,
                         grasp=index == attach or index in grasps,
                         truncated=last and not released))
    final = rows[-1]['state_after']
    success = release and lift is not None
    if success:
        stage = None
    elif attach is None:
        stage = 'grasp'
    elif lift is None:
        stage = 'lift'
    else:
        stage = 'place' if release else 'timeout'
    return dict(
        schema_version=1, task_id=task_id, task_fingerprint='a' * 64,
        object_provenance={'sha256': 'b' * 64}, provenance={'seed': 7},
        gate_profile=dict(profile_label='暫定プロファイル', close_gate_radius_m=0.04,
                          gate_discard_chunk=False),
        initial_state=_state(), steps=rows, first_attachment_step=attach,
        terminal=dict(success=success, failure_stage=stage, steps=count,
                      lift_achieved=final['lift_achieved'], object_pos=list(final['object_pos']),
                      placed_distance_m=0.01 if release else None))


def _report(records, expected_task_ids=('task-001',), offset=OFFSET):
    return report_rollout_trace_features(records, expected_task_ids=expected_task_ids,
                                         sphere_radius_m=RADIUS, departure_offset_m=offset)


def test_sphere_boundaries_and_subsequent_maximum_ties():
    maximum = 0.5
    record = _record([0, RADIUS, OFFSET, maximum, maximum, RADIUS],
                     attach=0, lift=1, release=True)
    task, = _report([record])['tasks']
    assert task == dict(
        task_id='task-001', point_count=6, minimum_distance_m=0, minimum_point_indices=[0],
        minimum_point_count=1, minimum_at_initial=True, minimum_at_terminal=False,
        sphere_interval_count=2, sphere_entry_count=1, sphere_exit_count=1, within_point_count=3,
        exact_radius_point_indices=[1, 5], exact_radius_point_count=2, initial_within=True,
        interval_point_counts=[2, 1], grasp_event_count=1,
        first_attachment_step=0, first_attachment_point_index=1, grasp_offset_norm_m=0.001,
        final_attached=False, final_released=True, final_lift_achieved=True,
        success=True, failure_stage=None, final_step_terminated=True, final_step_truncated=False,
        departures=[dict(minimum_point_index=0, subsequent_max_distance_m=maximum,
                         subsequent_max_point_indices=[3, 4],
                         subsequent_max_minus_minimum_m=maximum, first_departure_point_index=2,
                         first_departure_distance_m=OFFSET)])


def test_each_minimum_has_its_own_departure():
    near = 0.0625
    threshold = near + OFFSET
    record = _record([near, threshold, near, RADIUS])
    task, = _report([record])['tasks']
    assert task['minimum_point_indices'] == [0, 2]
    assert task['minimum_point_count'] == 2
    assert task['departures'] == [
        dict(minimum_point_index=0, subsequent_max_distance_m=threshold,
             subsequent_max_point_indices=[1], subsequent_max_minus_minimum_m=OFFSET,
             first_departure_point_index=1, first_departure_distance_m=threshold),
        dict(minimum_point_index=2, subsequent_max_distance_m=RADIUS,
             subsequent_max_point_indices=[3], subsequent_max_minus_minimum_m=RADIUS - near,
             first_departure_point_index=None, first_departure_distance_m=None),
    ]


def test_terminal_minimum_without_attachment():
    task, = _report([_record([RADIUS, 0])])['tasks']
    assert task['minimum_at_terminal'] is True
    assert task['departures'] == [
        dict(minimum_point_index=1, subsequent_max_distance_m=None,
             subsequent_max_point_indices=[], subsequent_max_minus_minimum_m=None,
             first_departure_point_index=None, first_departure_distance_m=None),
    ]
    keys = ('first_attachment_step', 'first_attachment_point_index', 'grasp_offset_norm_m',
            'final_attached', 'final_released', 'final_lift_achieved',
            'success', 'failure_stage', 'final_step_terminated', 'final_step_truncated')
    assert tuple(task[key] for key in keys) == (
        None, None, None, False, False, False, False, 'grasp', False, True)


def _count(*task_ids):
    return dict(count=len(task_ids), task_ids=list(task_ids))


def test_aggregates_follow_expected_order_without_mutating_inputs():
    records = [
        _record([0, OFFSET], task_id='all', attach=0),
        _record([RADIUS, 0], task_id='none'),
        _record([0, OFFSET, 0, RADIUS], task_id='some'),
    ]
    expected = ['some', 'none', 'all']
    original = deepcopy((records, expected))
    result = _report(records, expected)
    assert (records, expected) == original
    assert [task['task_id'] for task in result['tasks']] == expected
    assert result['record_count'] == 3
    assert result['schema_version'] == 1
    assert result['sphere_radius_m'] == RADIUS
    assert result['departure_offset_m'] == OFFSET
    assert result['integer_feature_distributions'] == dict(
        minimum_point_count=[dict(value=1, **_count('none', 'all')),
                             dict(value=2, **_count('some'))],
        sphere_interval_count=[dict(value=1, **_count('none', 'all')),
                               dict(value=2, **_count('some'))],
        sphere_entry_count=[dict(value=0, **_count('none', 'all')),
                            dict(value=1, **_count('some'))],
        sphere_exit_count=[dict(value=0, **_count('none')),
                           dict(value=1, **_count('some', 'all'))],
        within_point_count=[dict(value=1, **_count('all')), dict(value=2, **_count('none')),
                            dict(value=3, **_count('some'))],
        exact_radius_point_count=[dict(value=0, **_count('all')),
                                  dict(value=1, **_count('some', 'none'))],
        grasp_event_count=[dict(value=0, **_count('some', 'none')),
                           dict(value=1, **_count('all'))])
    assert result['flags'] == dict(
        initial_within=_count(*expected), minimum_at_initial=_count('some', 'all'),
        minimum_at_terminal=_count('none'), has_first_attachment=_count('all'),
        no_first_attachment=_count('some', 'none'), success=_count(),
        final_step_truncated=_count(*expected))
    assert result['departure_summary'] == dict(
        minimum_point_total=4, minimum_points_with_departure=2,
        minimum_points_without_departure=2,
        tasks_all_minimum_points_with_departure=_count('all'),
        tasks_some_minimum_points_with_departure=_count('some'),
        tasks_no_minimum_points_with_departure=_count('none'))


def test_flags_include_only_matching_tasks_in_expected_order():
    records = [
        _record([0, RADIUS, OFFSET, OFFSET], task_id='a', attach=0, lift=1, release=True),
        _record([OFFSET, RADIUS, 0, 0], task_id='b', attach=0, lift=1, release=True),
        _record([0, RADIUS], task_id='c'),
        _record([OFFSET, 0], task_id='d'),
    ]
    result = _report(records, ['d', 'c', 'b', 'a'])
    assert result['flags'] == dict(
        initial_within=_count('c', 'a'), minimum_at_initial=_count('c', 'a'),
        minimum_at_terminal=_count('d', 'b'), has_first_attachment=_count('b', 'a'),
        no_first_attachment=_count('d', 'c'), success=_count('b', 'a'),
        final_step_truncated=_count('d', 'c'))


@pytest.mark.parametrize('record_ids,expected,match', [
    (('a', 'a'), ('a',), 'task_id が重複'),
    (('a',), ('a', 'b'), r"欠落=\['b'\]"),
    (('a', 'b'), ('a',), r"余分=\['b'\]"),
])
def test_rejects_duplicate_missing_or_extra_records(record_ids, expected, match):
    records = tuple(_record([0, RADIUS], task_id=task_id) for task_id in record_ids)
    with pytest.raises(ValueError, match=match):
        _report(records, expected)


@pytest.mark.parametrize('expected', [[], ['a', 'a'], [' \t'], [1], 'a'])
def test_rejects_invalid_expected_ids(expected):
    with pytest.raises(ValueError, match='expected_task_ids'):
        _report([], expected)


@pytest.mark.parametrize('offset', [True, 0, -1, float('nan'), float('inf'), '0.25', 10 ** 400])
def test_rejects_invalid_departure_offset(offset):
    with pytest.raises(ValueError, match='departure_offset_m'):
        _report([_record([0, RADIUS])], offset=offset)


def test_rejects_non_sequence_records():
    with pytest.raises(ValueError, match='records'):
        _report(_record([0, RADIUS]))


def test_propagates_observation_validation_error():
    record = _record([0, RADIUS, OFFSET])
    record['steps'][1]['distance_before_m'] = 0
    with pytest.raises(ValueError, match='distance_before_m が前ステップの distance_after_m'):
        _report([record])


def test_departure_offset_is_required():
    with pytest.raises(TypeError, match='departure_offset_m'):
        report_rollout_trace_features([], expected_task_ids=['task-001'], sphere_radius_m=RADIUS)
