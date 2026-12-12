"""環境を動かさず、合成した辞書で軌跡観測の抽出を検査する。"""

from copy import deepcopy
from decimal import Decimal

import pytest

from so101_rl_env.rollout_trace_observation import observe_rollout_trace

RADIUS = 0.03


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


def _record(distances, *, attach=None, lift=None, release=False, grasps=()):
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
        schema_version=1, task_id='task-001', task_fingerprint='a' * 64,
        object_provenance={'sha256': 'b' * 64}, provenance={'seed': 7},
        gate_profile=dict(profile_label='暫定プロファイル', close_gate_radius_m=0.04,
                          gate_discard_chunk=False),
        initial_state=_state(), steps=rows, first_attachment_step=attach,
        terminal=dict(success=success, failure_stage=stage, steps=count,
                      lift_achieved=final['lift_achieved'], object_pos=list(final['object_pos']),
                      placed_distance_m=0.01 if release else None))


def _observe(distances, **kwargs):
    return observe_rollout_trace(_record(distances, **kwargs), sphere_radius_m=RADIUS)


def _interval(start, end, *, initial=False, terminal=False):
    return dict(start_point_index=start, end_point_index=end, point_count=end - start + 1,
                starts_at_initial=initial, ends_at_terminal=terminal)


def test_initial_point_is_sole_minimum():
    result = _observe([0.01, 0.05, 0.04])
    assert result['minimum'] == dict(distance_m=0.01, point_indices=[0])


def test_minimum_lists_all_exact_ties():
    result = _observe([0.05, 0.02, 0.04, 0.02, 0.020000001, 0.02])
    assert result['minimum'] == dict(distance_m=0.02, point_indices=[1, 3, 5])


def test_multiple_sphere_intervals():
    sphere = _observe([0.05, 0.02, 0.01, 0.06, 0.07, 0.02, 0.08])['sphere']
    assert sphere['intervals'] == [_interval(1, 2), _interval(5, 5)]
    assert sphere['within_point_count'] == 3
    assert sphere['entry_point_indices'] == [1, 5]
    assert sphere['exit_point_indices'] == [3, 6]
    assert sphere['exact_radius_point_indices'] == []
    assert sphere['initial_within'] is False


def test_exact_radius_is_within():
    result = _observe([0.05, RADIUS, 0.030000001, RADIUS])
    assert [p['within_sphere'] for p in result['points']] == [False, True, False, True]
    assert result['sphere']['exact_radius_point_indices'] == [1, 3]


def test_initial_within_is_not_an_entry():
    sphere = _observe([0.01, 0.02, 0.05])['sphere']
    assert sphere['initial_within'] is True
    assert sphere['intervals'] == [_interval(0, 1, initial=True)]
    assert sphere['entry_point_indices'] == []
    assert sphere['exit_point_indices'] == [2]


def test_terminal_within_has_no_exit():
    sphere = _observe([0.05, 0.02, 0.01])['sphere']
    assert sphere['intervals'] == [_interval(1, 2, terminal=True)]
    assert sphere['entry_point_indices'] == [1]
    assert sphere['exit_point_indices'] == []


def test_never_within():
    sphere = _observe([0.05, 0.04, 0.06])['sphere']
    assert sphere == dict(intervals=[], within_point_count=0, entry_point_indices=[],
                          exit_point_indices=[], exact_radius_point_indices=[],
                          initial_within=False)


def test_grasp_events_keep_order_without_reinterpretation():
    record = _record([0.08, 0.06, 0.05, 0.02, 0.01], attach=2, grasps=(0,))
    record['steps'][0].update(gate_suppressed=True, applied_action=[0] * 6)
    result = observe_rollout_trace(record, sphere_radius_m=RADIUS)
    assert result['grasp_events'] == [
        dict(step=0, point_index_after=1, distance_before_m=0.08, distance_after_m=0.06,
             attachment_transition='unchanged', attached_after=False, gate_suppressed=True),
        dict(step=2, point_index_after=3, distance_before_m=0.05, distance_after_m=0.02,
             attachment_transition='attached', attached_after=True, gate_suppressed=False),
    ]
    assert result['attachment']['first_attachment_step'] == 2
    assert result['attachment']['first_attachment_point_index'] == 3


def test_grasp_offset_is_taken_right_after_attachment():
    record = _record([0.05, 0.04, 0.02, 0.01], attach=1)
    record['steps'][1]['state_after']['grasp_offset'] = [0.003, 0.004, 0]
    record['steps'][2]['state_after']['grasp_offset'] = [0.006, 0.008, 0]
    attachment = observe_rollout_trace(record, sphere_radius_m=RADIUS)['attachment']
    assert attachment['grasp_offset'] == [0.003, 0.004, 0]
    assert [type(v) for v in attachment['grasp_offset']] == [float, float, int]
    assert attachment['grasp_offset_norm_m'] == pytest.approx(0.005)


@pytest.mark.parametrize('kwargs,success,stage,terminated', [
    (dict(attach=0, lift=1), False, 'timeout', False),
    (dict(attach=0, lift=1, release=True), True, None, True),
    (dict(attach=0, release=True), False, 'lift', True),
    (dict(), False, 'grasp', False),
])
def test_terminal_raw_values(kwargs, success, stage, terminated):
    record = _record([0.05, 0.02, 0.01, 0.01], **kwargs)
    result = observe_rollout_trace(record, sphere_radius_m=RADIUS)
    assert result['terminal'] == dict(record['terminal'], final_step_terminated=terminated,
                                      final_step_truncated=not terminated)
    assert result['terminal']['success'] is success
    assert result['terminal']['failure_stage'] == stage
    final = record['steps'][-1]['state_after']
    for key in ('attached', 'released', 'lift_achieved'):
        assert result['attachment'][f'final_{key}'] is final[key]


@pytest.mark.parametrize('radius', [
    True, False, '0.03', None, [0.03], 1j, float('nan'), float('inf'), float('-inf'), 0, -0.03,
    10 ** 400, Decimal('0.03'),
])
def test_rejects_invalid_radius(radius):
    with pytest.raises(ValueError, match='sphere_radius_m'):
        observe_rollout_trace(_record([0.05, 0.02]), sphere_radius_m=radius)


def test_radius_is_required():
    with pytest.raises(TypeError, match='sphere_radius_m'):
        observe_rollout_trace(_record([0.05, 0.02]))


def test_integer_radius_is_echoed_unchanged():
    radius = observe_rollout_trace(_record([2, 0.5]), sphere_radius_m=1)['sphere_radius_m']
    assert type(radius) is int and radius == 1


def test_large_integer_distances_stay_distinct():
    near, far = 2 ** 53, 2 ** 53 + 1
    record = _record([far, near], attach=0)
    result = observe_rollout_trace(record, sphere_radius_m=near)
    assert result['sphere_radius_m'] == near and type(result['sphere_radius_m']) is int
    assert [p['distance_m'] for p in result['points']] == [far, near]
    assert [p['within_sphere'] for p in result['points']] == [False, True]
    assert result['minimum'] == dict(distance_m=near, point_indices=[1])
    assert result['sphere']['exact_radius_point_indices'] == [1]
    event = result['grasp_events'][0]
    assert (event['distance_before_m'], event['distance_after_m']) == (far, near)
    distances = [p['distance_m'] for p in result['points']]
    distances += [event['distance_before_m'], event['distance_after_m']]
    assert all(type(v) is int for v in distances)


@pytest.mark.parametrize('mutate,match', [
    (lambda r: r['steps'][1].update(distance_before_m=0.07), '前ステップの distance_after_m'),
    (lambda r: r.update(first_attachment_step=0), 'first_attachment_step'),
    (lambda r: r.update(steps=[]), 'steps'),
])
def test_rejects_invalid_record(mutate, match):
    record = _record([0.05, 0.04, 0.02], attach=1)
    mutate(record)
    with pytest.raises(ValueError, match=match):
        observe_rollout_trace(record, sphere_radius_m=RADIUS)


def test_input_is_not_modified_or_shared():
    record = _record([0.05, 0.02, 0.01], attach=0)
    original = deepcopy(record)
    result = observe_rollout_trace(record, sphere_radius_m=RADIUS)
    assert record == original
    result['attachment']['grasp_offset'][0] = 9.0
    result['terminal']['object_pos'][0] = 9.0
    result['terminal']['success'] = True
    result['points'][0]['distance_m'] = 9.0
    result['grasp_events'].clear()
    assert record == original


def test_without_attachment():
    result = _observe([0.05, 0.02, 0.01])
    assert result['grasp_events'] == []
    assert result['attachment'] == dict(
        first_attachment_step=None, first_attachment_point_index=None, grasp_offset=None,
        grasp_offset_norm_m=None, final_attached=False, final_released=False,
        final_lift_achieved=False)


def test_points_follow_record_timing():
    result = _observe([0.05, 0.04, 0.02, 0.01], attach=0, lift=1, release=True)
    expected = [
        (None, 'initial', 0.05, False, False, False, False),
        (0, 'post_action', 0.04, True, False, False, False),
        (1, 'post_action', 0.02, True, True, False, True),
        (2, 'post_action', 0.01, False, True, True, True),
    ]
    keys = 'source_step phase distance_m attached lift_achieved released within_sphere'.split()
    assert result['points'] == [dict(zip(keys, values), point_index=index)
                                for index, values in enumerate(expected)]


def test_output_has_only_observation_keys():
    result = _observe([0.05, 0.02, 0.01], attach=0)
    assert result.keys() == set(
        'schema_version task_id task_fingerprint sphere_radius_m points minimum sphere '
        'grasp_events attachment terminal'.split())
    assert result['schema_version'] == 1
    assert result['task_id'] == 'task-001'
    assert result['task_fingerprint'] == 'a' * 64
    assert result['minimum'].keys() == {'distance_m', 'point_indices'}
    assert result['sphere'].keys() == set(
        'intervals within_point_count entry_point_indices exit_point_indices '
        'exact_radius_point_indices initial_within'.split())
    assert result['terminal'].keys() == set(
        'success failure_stage steps lift_achieved object_pos placed_distance_m '
        'final_step_terminated final_step_truncated'.split())
