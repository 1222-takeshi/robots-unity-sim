"""引き継ぎ梯子の物差しと判定帯の単体テスト。"""

import pytest

from so101_rl_env.handover import (
    handover_points,
    judge_ladder,
    ladder_seed_summary,
)


@pytest.mark.parametrize('dists,attached,expected', [
    ([], [], {'T1': None, 'T2': None, 'T3': None}),
    ([0.07], [False], {'T1': None, 'T2': None, 'T3': None}),
    ([0.07, 0.06, 0.05, 0.03, 0.02, 0.01],
     [False, False, False, False, True, True], {'T1': 2, 'T2': 4, 'T3': 5}),
    ([0.03], [True], {'T1': 1, 'T2': 1, 'T3': 1}),
])
def test_handover_points(dists, attached, expected):
    assert handover_points(dists, attached) == expected


def _row(policy, t0, t1, t2, t3):
    return {
        'policy_success': policy,
        't0_success': t0,
        'handover': {
            point: None if result is None else {'success': result}
            for point, result in zip(('T1', 'T2', 'T3'), (t1, t2, t3))
        },
    }


def test_ladder_seed_summary():
    summary = ladder_seed_summary([
        _row(True, False, True, False, True),
        _row(False, True, True, True, True),
        _row(False, True, False, None, None),
        _row(False, True, None, None, None),
    ])
    assert summary == {
        'episodes': 4,
        'policy_successes': 1,
        'points': {
            'T0': {'n': 4, 'c': 3, 'rate': 0.75,
                   'recovery': 3, 'regression': 1, 'r': 2},
            'T1': {'n': 3, 'c': 2, 'rate': 2 / 3,
                   'recovery': 1, 'regression': 0, 'r': 1},
            'T2': {'n': 2, 'c': 1, 'rate': 0.5,
                   'recovery': 1, 'regression': 1, 'r': 0},
            'T3': {'n': 2, 'c': 2, 'rate': 1.0,
                   'recovery': 1, 'regression': 0, 'r': 1},
        },
        'segments': {'D0': 1, 'D1': 1, 'D2': -1, 'D3': 1},
    }


def _seed(episodes, t0, t1, t2, t3_n=0, t3_c=0):
    return ladder_seed_summary([
        _row(False, i < t0, True if i < t1 else None,
             True if i < t2 else None, i < t3_c if i < t3_n else None)
        for i in range(episodes)
    ])


def test_judge_ladder_main_segment():
    result = judge_ladder([_seed(40, 40, 0, 0),
                           _seed(40, 34, 24, 9),
                           _seed(40, 34, 24, 9)])
    assert result == {
        'mean_segments': {'D0': 20.0, 'D1': 10.0, 'D2': 6.0, 'D3': 0.0},
        'pooled_rates': {'T0': 0.90, 'T1': 1.0, 'T2': 1.0, 'T3': None},
        'max_segment': 'D0',
        'second_segment': 'D1',
        'gap': 10.0,
        'main_segment': 'D0',
        'hold_reason': None,
        'seed_max_segments': ['D0', 'D1', 'D1'],
        'single_seed_dependence': True,
        't3_reproduction': 'hold',
    }


@pytest.mark.parametrize('seed,reason,gap', [
    (_seed(40, 35, 10, 0), 'state_health', 15),
    (_seed(40, 35, 17, 0), 'state_health', 1),
    (_seed(40, 40, 20, 0), 'gap_too_small', 0),
])
def test_judge_ladder_hold(seed, reason, gap):
    result = judge_ladder([seed] * 3)
    assert result['main_segment'] is None
    assert result['hold_reason'] == reason
    assert result['gap'] == gap
    assert result['seed_max_segments'] == ['D0'] * 3
    assert result['single_seed_dependence'] is False


@pytest.mark.parametrize('total_success,expected', [
    (18, 'reproduced'),
    (15, 'not_reproduced'),
    (16, 'hold'),
    (17, 'hold'),
])
def test_judge_ladder_t3_reproduction(total_success, expected):
    result = judge_ladder([
        _seed(30, 30, 18, 18, 18, total_success - 1),
        _seed(30, 30, 1, 1, 1, 1),
        _seed(30, 30, 1, 1, 1, 0),
    ])
    assert result['pooled_rates']['T3'] == total_success / 20
    assert result['t3_reproduction'] == expected


def test_judge_ladder_without_reached_points():
    seed = ladder_seed_summary([])
    result = judge_ladder([seed] * 3)
    assert all(rate is None for rate in result['pooled_rates'].values())
    assert result['main_segment'] is None
    assert result['hold_reason'] == 'state_health'
    assert result['t3_reproduction'] == 'hold'
