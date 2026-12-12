"""検証済みの全状態ロールアウト記録から生の軌跡観測を抽出する。

分類、採取判定、合否判定は行わず、TA の合格を示すものでもない。限界は次のとおり。
- 現行の記録は付着後の落下継続、複数回の付着、途中離脱後の再付着を表現できないため、
  TA3 全体は覆わない。
- 記録の真正性は確認せず、距離の再計算も実環境での証明もしない。
- 色などの条件は構造化しない。画像と教師データは扱わない。
- 球内は「距離が指定半径以下」とするが、正式な分類式を固定するものではない。
- 点数は実時間を表さない。
"""

import math
import sys

from .rollout_record import validate_record

SCHEMA_VERSION = 1


def _radius(value):
    """有限の正値を検証し、元値のまま返す。

    受理する型は記録側の _vector と同じ int と float のみ（type 判定、bool は除外）。
    Decimal などそれ以外の型は ValueError。
    """
    if type(value) not in (int, float):
        raise ValueError('sphere_radius_m は int か float が必要です')
    if not (abs(value) <= sys.float_info.max
            and (type(value) is not float or math.isfinite(value)) and value > 0):
        raise ValueError('sphere_radius_m は有限の正値が必要です')
    return value


def _point(index, distance, state, radius):
    """index 0 は初期状態、k>=1 は steps[k-1] の行動直後。"""
    return dict(point_index=index, source_step=index - 1 if index else None,
                phase='post_action' if index else 'initial', distance_m=distance,
                attached=state['attached'], lift_achieved=state['lift_achieved'],
                released=state['released'], within_sphere=distance <= radius)


def _sphere(points, radius):
    """球内の連続区間と出入りの点を列挙する。初期から球内の場合は侵入に数えない。"""
    last = len(points) - 1
    inside = [point['within_sphere'] for point in points]
    starts = [k for k, now in enumerate(inside) if now and (k == 0 or not inside[k - 1])]
    ends = [k for k, now in enumerate(inside) if now and (k == last or not inside[k + 1])]
    return dict(
        intervals=[dict(start_point_index=start, end_point_index=end,
                        point_count=end - start + 1, starts_at_initial=start == 0,
                        ends_at_terminal=end == last)
                   for start, end in zip(starts, ends)],
        within_point_count=sum(inside),
        entry_point_indices=[k for k in starts if k > 0],
        exit_point_indices=[k + 1 for k in ends if k < last],
        exact_radius_point_indices=[p['point_index'] for p in points if p['distance_m'] == radius],
        initial_within=inside[0])


def _grasp_event(row):
    """grasp_event が真のステップを記録値のまま写す。"""
    return dict(step=row['step'], point_index_after=row['step'] + 1,
                distance_before_m=row['distance_before_m'],
                distance_after_m=row['distance_after_m'],
                attachment_transition=row['attachment_transition'],
                attached_after=row['state_after']['attached'],
                gate_suppressed=row['gate_suppressed'])


def _attachment(record):
    """初回付着の位置と直後の grasp_offset、最終状態のフラグを返す。"""
    first = record['first_attachment_step']
    offset = None
    if first is not None:
        offset = list(record['steps'][first]['state_after']['grasp_offset'])
    final = record['steps'][-1]['state_after']
    return dict(first_attachment_step=first,
                first_attachment_point_index=None if first is None else first + 1,
                grasp_offset=offset,
                grasp_offset_norm_m=None if offset is None else math.hypot(*offset),
                final_attached=final['attached'], final_released=final['released'],
                final_lift_achieved=final['lift_achieved'])


def observe_rollout_trace(record, *, sphere_radius_m):
    """記録を検証し、その写しから軌跡の生観測を返す。入力は変更しない。

    記録が検証に通らない場合と、半径が有限の正値でない場合は ValueError。
    最接近点は完全一致するものをすべて返し、許容差や代表点の選定は行わない。
    """
    radius = _radius(sphere_radius_m)
    record = validate_record(record)
    rows = record['steps']
    samples = [(rows[0]['distance_before_m'], record['initial_state'])]
    samples += [(row['distance_after_m'], row['state_after']) for row in rows]
    points = [_point(k, distance, state, radius) for k, (distance, state) in enumerate(samples)]
    nearest = min(point['distance_m'] for point in points)
    final = rows[-1]
    return dict(
        schema_version=SCHEMA_VERSION, task_id=record['task_id'],
        task_fingerprint=record['task_fingerprint'], sphere_radius_m=radius, points=points,
        minimum=dict(distance_m=nearest,
                     point_indices=[p['point_index'] for p in points if p['distance_m'] == nearest]),
        sphere=_sphere(points, radius),
        grasp_events=[_grasp_event(row) for row in rows if row['grasp_event']],
        attachment=_attachment(record),
        terminal=dict(record['terminal'], final_step_terminated=final['terminated'],
                      final_step_truncated=final['truncated']))
