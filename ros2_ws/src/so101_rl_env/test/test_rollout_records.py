"""方策ロールアウトの標準記録の単体テスト。"""

import numpy as np
import pytest

from so101_rl_env.rollout_records import (
    SPHERE_RADIUS_M,
    classify_episode,
    close_event_records,
    sphere_entry_record,
    standard_episode_record,
)


def test_close_inside_and_grasp():
    rel = np.array([[0.04, 0.0, 0.0], [-0.01, 0.02, -0.01]])
    record = standard_episode_record(rel, [1], grasp_step=1)

    assert record['close_timing_class'] == 'closed_inside'
    assert record['grasp_failure_class'] is None
    assert len(record['close_events']) == 1
    event = record['first_close_event']
    assert event == record['close_events'][0]
    assert event['step'] == 1
    assert event['grasped'] is True
    assert (event['dx'], event['dy'], event['dz']) == (-0.01, 0.02, -0.01)
    assert event['dist_m'] == pytest.approx(np.sqrt(6) * 0.01)


@pytest.mark.parametrize(('x', 'close_steps', 'timing', 'failure'), [
    ([0.02, 0.04], [1], 'closed_outside', 'closed_after_exit'),
    ([0.04, 0.02], [0], 'closed_outside', 'closed_before_entry'),
    ([0.04], [0], 'closed_outside', 'closed_before_entry'),
    ([0.04, 0.02], [], 'no_close', 'entered_no_close'),
    ([0.04], [], 'no_close', 'never_entered'),
])
def test_classify_failure(x, close_steps, timing, failure):
    rel = np.zeros((len(x), 3))
    rel[:, 0] = x

    assert classify_episode(rel, close_steps) == {
        'close_timing_class': timing,
        'grasp_failure_class': failure,
    }


def test_dwell_counts_only_inside_steps_before_first_close():
    rel = np.zeros((6, 3))
    rel[:, 0] = [0.04, SPHERE_RADIUS_M, 0.04, 0.02, 0.02, 0.01]

    assert sphere_entry_record(rel, [4, 5], grasp_step=4) == {
        'entered': True,
        'first_entry_step': 1,
        'dwell_steps_before_first_close': 2,
    }
    assert sphere_entry_record(rel, [])['dwell_steps_before_first_close'] == 4


def test_boundary_grasp_and_later_close_event():
    rel = np.array([[0.04, 0.0, 0.0], [SPHERE_RADIUS_M, 0.0, 0.0],
                    [0.05, 0.0, 0.0], [0.01, 0.0, 0.0]])
    record = standard_episode_record(rel, [1, 2], grasp_step=1)

    assert record['close_timing_class'] == 'closed_inside'
    assert record['grasp_failure_class'] is None
    assert record['sphere'] == {
        'entered': True,
        'first_entry_step': 1,
        'dwell_steps_before_first_close': 0,
    }
    assert [(event['step'], event['grasped']) for event in record['close_events']] == [
        (1, True), (2, False),
    ]


def test_sphere_window_ends_at_grasp_step():
    rel = np.array([[0.04, 0.0, 0.0], [0.02, 0.0, 0.0],
                    [0.05, 0.0, 0.0], [0.01, 0.0, 0.0]])
    # 閉イベント前の打ち切りとは独立に、分析窓の終端を確認する。
    assert sphere_entry_record(rel, [], grasp_step=1) == {
        'entered': True,
        'first_entry_step': 1,
        'dwell_steps_before_first_close': 1,
    }


def test_later_grasp_uses_first_close_for_timing():
    rel = np.array([[0.04, 0.0, 0.0], [0.02, 0.0, 0.0]])
    assert classify_episode(rel, [0, 1], grasp_step=1) == {
        'close_timing_class': 'closed_outside',
        'grasp_failure_class': None,
    }


def test_empty_episode():
    assert standard_episode_record(np.empty((0, 3)), []) == {
        'close_events': [],
        'first_close_event': None,
        'sphere': {
            'entered': False,
            'first_entry_step': None,
            'dwell_steps_before_first_close': 0,
        },
        'close_timing_class': 'no_close',
        'grasp_failure_class': 'never_entered',
    }


@pytest.mark.parametrize('record_function', [
    close_event_records, sphere_entry_record, classify_episode, standard_episode_record,
])
@pytest.mark.parametrize(('length', 'step'), [(2, -1), (2, 2), (0, 0)])
def test_close_step_out_of_range(record_function, length, step):
    with pytest.raises(ValueError):
        record_function(np.zeros((length, 3)), [step])
