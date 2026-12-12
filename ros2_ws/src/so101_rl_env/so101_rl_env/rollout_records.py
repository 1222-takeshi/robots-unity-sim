"""SO-101 の色分けピック＆プレースの方策ロールアウトを標準記録にまとめる。

rel の各行は手先（TCP）から対象物中心を引いた符号付きの 3 次元成分。
グリッパ状態が閉しきい値 0.8 を上向きに跨いだステップを閉イベントとし、
その時点で手先が対象物中心から半径 0.03 m 以内なら掴みが成立する。
球への侵入と滞在は掴み成立ステップまで（そのステップを含む）を集計し、
成立しなければ全ステップを集計する。閉イベントは全件記録し、分類には
最初の閉イベントを使う。
"""

import numpy as np


SPHERE_RADIUS_M = 0.03


def _checked_close_steps(close_steps, length):
    steps = list(close_steps)
    for step in steps:
        if not 0 <= step < length:
            raise ValueError(f'close_steps の添字が範囲外です: {step}')
    return steps


def close_event_records(rel, close_steps, grasp_step=None):
    """全閉イベントのステップ、距離、相対位置、掴み成立有無を返す。"""
    steps = _checked_close_steps(close_steps, len(rel))
    records = []
    for step in steps:
        offset = np.asarray(rel[step], dtype=float)
        dx, dy, dz = map(float, offset)
        records.append({
            'step': int(step),
            'dist_m': float(np.linalg.norm(offset)),
            'dx': dx,
            'dy': dy,
            'dz': dz,
            'grasped': bool(step == grasp_step),
        })
    return records


def sphere_entry_record(rel, close_steps, grasp_step=None):
    """分析窓内の初回侵入と、最初の閉イベント前の球内ステップ数を返す。"""
    steps = _checked_close_steps(close_steps, len(rel))
    window = rel if grasp_step is None else rel[:grasp_step + 1]
    inside = np.linalg.norm(np.asarray(window, dtype=float), axis=1) <= SPHERE_RADIUS_M
    entries = np.flatnonzero(inside)
    first_close_step = steps[0] if steps else len(inside)
    return {
        'entered': bool(entries.size),
        'first_entry_step': int(entries[0]) if entries.size else None,
        'dwell_steps_before_first_close': int(np.count_nonzero(inside[:first_close_step])),
    }


def _classify(first_close, sphere, grasp_step):
    if first_close is None:
        timing = 'no_close'
    elif first_close['dist_m'] <= SPHERE_RADIUS_M:
        timing = 'closed_inside'
    else:
        timing = 'closed_outside'

    if grasp_step is not None:
        failure = None
    elif first_close is None:
        failure = 'entered_no_close' if sphere['entered'] else 'never_entered'
    elif sphere['dwell_steps_before_first_close'] == 0:
        failure = 'closed_before_entry'
    elif timing == 'closed_outside':
        failure = 'closed_after_exit'
    else:
        raise ValueError('球内の閉イベントに対応する grasp_step がありません')
    return {'close_timing_class': timing, 'grasp_failure_class': failure}


def classify_episode(rel, close_steps, grasp_step=None):
    """最初の閉イベントの位置と、掴みが成立しなかった理由を返す。"""
    steps = list(close_steps)
    events = close_event_records(rel, steps, grasp_step)
    sphere = sphere_entry_record(rel, steps, grasp_step)
    return _classify(events[0] if events else None, sphere, grasp_step)


def standard_episode_record(rel, close_steps, grasp_step=None):
    """閉イベント、球への侵入と滞在、分類をまとめて返す。"""
    steps = list(close_steps)
    events = close_event_records(rel, steps, grasp_step)
    first_close = events[0] if events else None
    sphere = sphere_entry_record(rel, steps, grasp_step)
    return {
        'close_events': events,
        'first_close_event': first_close,
        'sphere': sphere,
        **_classify(first_close, sphere, grasp_step),
    }
