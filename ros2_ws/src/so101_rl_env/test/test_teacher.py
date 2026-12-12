"""模倣学習の先生役、特に第5ラウンドで追加した最終アプローチ
区間の多様化計画（approach_plan）の単体テスト。

torch / stable_baselines3 は読まない（CI の pytest 環境に無い
ため）。到達区間の強化学習方策は使わず（rl_model=None）、
最終アプローチ区間以降の決め打ち手順だけを対象にする。
"""

import numpy as np
import pytest

from so101_rl_env.collect_corrections import restore_env, state_of
from so101_rl_env.kinematics import load_chain
from so101_rl_env.pickplace import (COLORS, PLACE_RADIUS_M, ZONES,
                                    PickPlaceEnv, generate_tasks)
from so101_rl_env.teacher import (APPROACH_TOL_M, BUDGETS, FINAL_TOL_M,
                                  Teacher, draw_approach_plan,
                                  evaluate_teacher)
from so101_rl_env.urdf import default_urdf_path

HOVER_DZ_RANGE = (0.02, 0.05)
HOVER_HORIZ_MAX_M = 0.03


def _task():
    chain = load_chain(default_urdf_path())
    tasks, _ = generate_tasks(chain, seed=0, count=1)
    return tasks[0]


class _TrackingEnv(PickPlaceEnv):
    """step ごとに手先・対象物の位置と掴みイベントを記録する。"""

    def __init__(self):
        super().__init__(None)
        self.trace = []

    def step(self, action):
        obs, terminated, truncated, info = super().step(action)
        self.trace.append({
            'tcp': info['tcp'].copy(),
            'object_pos': info['object_pos'].copy(),
            'attached': info['attached'],
            'grasp_event': info['grasp_event'],
        })
        return obs, terminated, truncated, info


def _hover_band_frames(trace):
    """掴む前にホバー帯（dz 0.02〜0.05 m・水平 0.03 m 以内）に
    いたフレーム数と、掴みイベント時の手先と対象物の距離。"""
    band = 0
    grasp_dist = None
    for fr in trace:
        rel = fr['tcp'] - fr['object_pos']
        horiz = float(np.hypot(rel[0], rel[1]))
        if fr['grasp_event']:
            grasp_dist = float(np.linalg.norm(rel))
            break
        if (HOVER_DZ_RANGE[0] <= rel[2] <= HOVER_DZ_RANGE[1]
                and horiz <= HOVER_HORIZ_MAX_M):
            band += 1
    return band, grasp_dist


def test_draw_approach_plan_deterministic():
    for kind in ('varied', 'hover'):
        rng_a = np.random.default_rng(123)
        rng_b = np.random.default_rng(123)
        plans_a = [draw_approach_plan(rng_a, kind) for _ in range(50)]
        plans_b = [draw_approach_plan(rng_b, kind) for _ in range(50)]
        assert plans_a == plans_b


def test_draw_approach_plan_ranges():
    rng = np.random.default_rng(7)
    for _ in range(200):
        plan = draw_approach_plan(rng, 'varied')
        heights = plan['via_heights_m']
        assert 1 <= len(heights) <= 2
        assert all(0.03 <= h <= 0.20 for h in heights)
        if len(heights) == 2:
            assert heights[0] > heights[1]
    for _ in range(200):
        plan = draw_approach_plan(rng, 'hover')
        assert 0.02 <= plan['hover_dz_m'] <= 0.05
        assert 25 <= plan['dwell_frames'] <= 100


def test_teacher_without_plan_succeeds_without_dwell():
    task = _task()
    env = _TrackingEnv()
    result = Teacher(rl_model=None).run(env, task)
    assert result['success']
    assert result['approach_plan'] is None
    band, grasp_dist = _hover_band_frames(env.trace)
    # 計画なしでは意図的な滞留はなく、ホバー帯の通過は短い。
    assert band < 25
    # 終端条件どおり、閉じるのは許容 0.015 m 以内に寄せてから。
    assert grasp_dist is not None and grasp_dist <= FINAL_TOL_M + 1e-9


def test_teacher_default_run_is_deterministic():
    task = _task()
    results = []
    for _ in range(2):
        env = _TrackingEnv()
        results.append(Teacher(rl_model=None).run(env, task))
    assert results[0]['steps'] == results[1]['steps']
    assert results[0]['success'] == results[1]['success']


def test_teacher_hover_plan_dwells_then_grasps():
    task = _task()
    plan = {'kind': 'hover', 'hover_dz_m': 0.035, 'dwell_frames': 60}
    env = _TrackingEnv()
    result = Teacher(rl_model=None).run(env, task, approach_plan=plan)
    assert result['success']
    assert result['approach_plan'] == plan
    band, grasp_dist = _hover_band_frames(env.trace)
    # 滞留ぶん（60 フレーム）以上ホバー帯に留まってから掴む。
    assert band >= plan['dwell_frames']
    # 滞留の後も、閉じるのは許容 0.015 m 以内に寄せ切ってから。
    assert grasp_dist is not None and grasp_dist <= FINAL_TOL_M + 1e-9


def test_teacher_varied_plan_uses_via_points():
    task = _task()
    plan = {'kind': 'varied', 'via_heights_m': [0.15, 0.05]}
    env = _TrackingEnv()
    result = Teacher(rl_model=None).run(env, task, approach_plan=plan)
    assert result['success']
    # 掴む前に、高い側の中間点（+0.15 m）の近くを通過している。
    dzs = [fr['tcp'][2] - fr['object_pos'][2]
           for fr in env.trace if not fr['attached']]
    assert max(dzs) >= 0.13


class _ResetCountingEnv(PickPlaceEnv):
    """reset の呼び出し回数を数える。"""

    def __init__(self):
        super().__init__(None)
        self.reset_count = 0

    def reset(self, task):
        self.reset_count += 1
        return super().reset(task)


def _waypoint_state(task):
    """ブロック上空の経由点まで寄せた時点の環境状態を返す。"""
    env = PickPlaceEnv()
    env.reset(task)
    waypoint = task['block_pos'] + np.array([0.0, 0.0, 0.12])
    assert Teacher(rl_model=None)._move_jt(
        env, waypoint, BUDGETS['approach_jt'], APPROACH_TOL_M)
    return state_of(env)


def test_takeover_succeeds_from_restored_state():
    task = _task()
    state = _waypoint_state(task)
    env = restore_env(PickPlaceEnv(), task, state)
    result = Teacher(rl_model=None).takeover(env, task)
    assert result['success']
    assert result['failure_stage'] is None
    assert result['reached_tol']
    assert result['approach_steps'] > 0


def test_takeover_does_not_reset_env():
    task = _task()
    state = _waypoint_state(task)
    env = restore_env(_ResetCountingEnv(), task, state)
    count_after_restore = env.reset_count
    result = Teacher(rl_model=None).takeover(env, task)
    assert env.reset_count == count_after_restore
    assert state['steps'] > 0
    assert result['steps'] > state['steps']


@pytest.mark.parametrize('zone_color', COLORS)
def test_teacher_places_at_instructed_zone(zone_color):
    task = dict(_task(), zone_color=zone_color)
    env = PickPlaceEnv()
    result = Teacher(rl_model=None).run(env, task)
    assert result['success']
    assert np.linalg.norm(
        env.object_pos[:2] - ZONES[zone_color][:2]) <= PLACE_RADIUS_M


def test_takeover_places_at_instructed_zone():
    base = _task()
    zone_color = next(c for c in COLORS if c != base['color'])
    task = dict(base, zone_color=zone_color)
    env = restore_env(PickPlaceEnv(), task, _waypoint_state(task))
    assert Teacher(rl_model=None).takeover(env, task)['success']
    assert np.linalg.norm(
        env.object_pos[:2] - ZONES[zone_color][:2]) <= PLACE_RADIUS_M


class _MisplacingEnv(PickPlaceEnv):
    """離した対象物を、対象物と同色の置き場へ移す。"""

    def step(self, action):
        obs, terminated, truncated, info = super().step(action)
        if info['release_event']:
            self.object_pos = ZONES[self.color].copy()
        return obs, terminated, truncated, info


def test_teacher_reports_color_for_same_color_zone_when_instructed_other():
    base = _task()
    zone_color = next(c for c in COLORS if c != base['color'])
    result = Teacher(rl_model=None).run(
        _MisplacingEnv(), dict(base, zone_color=zone_color))
    assert not result['success']
    assert result['failure_stage'] == 'color'


def test_evaluate_teacher_records_zone_color():
    base = _task()
    zone_color = next(c for c in COLORS if c != base['color'])
    results, _ = evaluate_teacher([base, dict(base, zone_color=zone_color)])
    assert [r['zone_color'] for r in results] == [base['color'], zone_color]


def test_teacher_run_and_takeover_use_resolved_zone_center(monkeypatch):
    base = _task()
    custom_zone = [0.22, -0.05, 0.06]
    task = {
        **base,
        'zone_color': 'blue',
        '_resolved_object': {
            'start_center_m': base['block_pos'].tolist(),
            'start_rest_center_height_m': float(base['block_pos'][2]),
            'release_rest_center_height_m': 0.06,
            'zone_center_m': custom_zone,
            'start_surface_id': 'reference_desk',
            'release_surface_id': 'tray_release',
        },
    }
    captured_zones = []
    teacher = Teacher(rl_model=None)
    orig_finish = teacher._finish_after_grasp

    def spy_finish(env, t, block, zone, plan=None):
        captured_zones.append(np.array(zone, dtype=float))
        return orig_finish(env, t, block, zone, plan=plan)

    monkeypatch.setattr(teacher, '_finish_after_grasp', spy_finish)

    run_env = PickPlaceEnv()
    run_res = teacher.run(run_env, task)
    assert run_res['success']
    np.testing.assert_allclose(captured_zones[-1], custom_zone)
    assert run_env.object_pos[2] == pytest.approx(0.06)

    takeover_env = restore_env(PickPlaceEnv(), task, _waypoint_state(task))
    takeover_res = teacher.takeover(takeover_env, task)
    assert takeover_res['success']
    np.testing.assert_allclose(captured_zones[-1], custom_zone)
    assert takeover_env.object_pos[2] == pytest.approx(0.06)
