"""申告されたロールアウト記録の軌跡特徴と分布を集計する。

記録の真正性は確認せず、距離の再計算も実環境での証明もしない。
現行記録は付着後の落下継続、複数回の付着、途中離脱後の再付着を表現できず、
TA3 全体は覆わない。分布は代表性、分類やトリガの正しさ、TA3 の実確認、
登録可否を意味しない。点数は実時間を表さない。
厳密分類式、採取トリガ式、球半径と離反オフセットの正式値、ゲート規則、
試料数、許容不一致数、境界ケースの正式集合と名前は固定しない。
"""

import math
import sys

from .rollout_trace_observation import observe_rollout_trace

SCHEMA_VERSION = 1
_INTEGER_FEATURES = (
    'minimum_point_count', 'sphere_interval_count', 'sphere_entry_count',
    'sphere_exit_count', 'within_point_count', 'exact_radius_point_count', 'grasp_event_count',
)


def _departure(points, index, minimum, threshold):
    """最接近点より後の最大距離と、指定距離への初回到達を返す。"""
    later = points[index + 1:]
    maximum = max((point['distance_m'] for point in later), default=None)
    first = next((point for point in later if point['distance_m'] >= threshold), None)
    return dict(
        minimum_point_index=index,
        subsequent_max_distance_m=maximum,
        subsequent_max_point_indices=[p['point_index'] for p in later
                                      if p['distance_m'] == maximum],
        subsequent_max_minus_minimum_m=None if maximum is None else maximum - minimum,
        first_departure_point_index=None if first is None else first['point_index'],
        first_departure_distance_m=None if first is None else first['distance_m'])


def _task_features(observation, offset):
    """入口の観測値からタスクごとの特徴を取り出す。"""
    points = observation['points']
    minimum = observation['minimum']['distance_m']
    indices = list(observation['minimum']['point_indices'])
    sphere = observation['sphere']
    exact = list(sphere['exact_radius_point_indices'])
    attachment = observation['attachment']
    terminal = observation['terminal']
    return dict(
        task_id=observation['task_id'], point_count=len(points),
        minimum_distance_m=minimum, minimum_point_indices=indices,
        minimum_point_count=len(indices), minimum_at_initial=0 in indices,
        minimum_at_terminal=points[-1]['point_index'] in indices,
        sphere_interval_count=len(sphere['intervals']),
        sphere_entry_count=len(sphere['entry_point_indices']),
        sphere_exit_count=len(sphere['exit_point_indices']),
        within_point_count=sphere['within_point_count'],
        exact_radius_point_indices=exact, exact_radius_point_count=len(exact),
        initial_within=sphere['initial_within'],
        interval_point_counts=[interval['point_count'] for interval in sphere['intervals']],
        grasp_event_count=len(observation['grasp_events']),
        first_attachment_step=attachment['first_attachment_step'],
        first_attachment_point_index=attachment['first_attachment_point_index'],
        grasp_offset_norm_m=attachment['grasp_offset_norm_m'],
        final_attached=attachment['final_attached'], final_released=attachment['final_released'],
        final_lift_achieved=attachment['final_lift_achieved'],
        success=terminal['success'], failure_stage=terminal['failure_stage'],
        final_step_terminated=terminal['final_step_terminated'],
        final_step_truncated=terminal['final_step_truncated'],
        departures=[_departure(points, index, minimum, minimum + offset) for index in indices])


def _task_count(task_ids):
    """タスク ID の一覧と件数を返す。"""
    return dict(count=len(task_ids), task_ids=task_ids)


def _distribution(tasks, feature):
    """値の昇順に件数とタスク ID を並べる。"""
    groups = {}
    for task in tasks:
        groups.setdefault(task[feature], []).append(task['task_id'])
    return [dict(value=value, **_task_count(groups[value])) for value in sorted(groups)]


def _flags(tasks):
    """各フラグが真のタスクを期待順に集める。"""
    keys = ('initial_within', 'minimum_at_initial', 'minimum_at_terminal', 'success',
            'final_step_truncated')
    flags = {key: _task_count([task['task_id'] for task in tasks if task[key]]) for key in keys}
    flags['has_first_attachment'] = _task_count(
        [task['task_id'] for task in tasks if task['first_attachment_step'] is not None])
    flags['no_first_attachment'] = _task_count(
        [task['task_id'] for task in tasks if task['first_attachment_step'] is None])
    return flags


def _departure_summary(tasks):
    """最接近点ごとの到達有無とタスクごとの内訳を集計する。"""
    all_ids, some_ids, no_ids = [], [], []
    minimum_total = with_departure = 0
    for task in tasks:
        total = task['minimum_point_count']
        reached = sum(d['first_departure_point_index'] is not None for d in task['departures'])
        minimum_total += total
        with_departure += reached
        if reached == total:
            all_ids.append(task['task_id'])
        elif reached:
            some_ids.append(task['task_id'])
        else:
            no_ids.append(task['task_id'])
    return dict(
        minimum_point_total=minimum_total, minimum_points_with_departure=with_departure,
        minimum_points_without_departure=minimum_total - with_departure,
        tasks_all_minimum_points_with_departure=_task_count(all_ids),
        tasks_some_minimum_points_with_departure=_task_count(some_ids),
        tasks_no_minimum_points_with_departure=_task_count(no_ids))


def report_rollout_trace_features(records, *, expected_task_ids, sphere_radius_m,
                                  departure_offset_m):
    """記録を観測入口に通し、期待タスク順で特徴と集計を返す。

    記録0件では入口検証が走らないため、空の expected_task_ids は受け付けない。
    浮動小数は計算値どおりに扱い、許容差は設けない。
    """
    if not isinstance(expected_task_ids, (list, tuple)) or not expected_task_ids:
        raise ValueError('expected_task_ids は非空の list か tuple が必要です')
    if any(not isinstance(task_id, str) or not task_id.strip() for task_id in expected_task_ids):
        raise ValueError('expected_task_ids の要素は非空白文字列が必要です')
    expected = set(expected_task_ids)
    if len(expected) != len(expected_task_ids):
        raise ValueError('expected_task_ids に重複があります')
    offset = departure_offset_m
    if type(offset) not in (int, float):
        raise ValueError('departure_offset_m は int か float が必要です')
    if not (abs(offset) <= sys.float_info.max
            and (type(offset) is not float or math.isfinite(offset)) and offset > 0):
        raise ValueError('departure_offset_m は有限の正値が必要です')
    if not isinstance(records, (list, tuple)):
        raise ValueError('records は list か tuple が必要です')

    observations = {}
    for record in records:
        observation = observe_rollout_trace(record, sphere_radius_m=sphere_radius_m)
        task_id = observation['task_id']
        if task_id in observations:
            raise ValueError(f'task_id が重複しています: {task_id!r}')
        observations[task_id] = observation
    if observations.keys() != expected:
        missing = sorted(expected - observations.keys())
        extra = sorted(observations.keys() - expected)
        raise ValueError(f'task_id に過不足があります（欠落={missing!r}、余分={extra!r}）')

    tasks = [_task_features(observations[task_id], offset) for task_id in expected_task_ids]
    return dict(
        schema_version=SCHEMA_VERSION, record_count=len(tasks),
        sphere_radius_m=observations[expected_task_ids[0]]['sphere_radius_m'],
        departure_offset_m=offset, tasks=tasks,
        integer_feature_distributions={key: _distribution(tasks, key) for key in _INTEGER_FEATURES},
        flags=_flags(tasks), departure_summary=_departure_summary(tasks))
