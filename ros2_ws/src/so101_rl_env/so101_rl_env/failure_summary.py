"""ロールアウトトレースから失敗分類を自動集計する。

ラウンドごとの診断コピー（analyze_records 系・接近分類系）で
繰り返していた集計を、標準記録（rollout_records）への薄い
集計層として共通化する。入力は diag_trace 系のトレース JSON
（results の各要素が trace の dist／dist_xy／dz と grasp_events、
success、failure_stage、steps を持つもの）。トレースには
dx／dy の内訳が無いため、rel は (dist_xy, 0, dz) で代用する
（3 次元距離と dz は保たれる）。
"""

import json

import numpy as np

from so101_rl_env.rollout_records import (
    SPHERE_RADIUS_M,
    standard_episode_record,
)

REACH_LINE_M = 0.06


def classify_approach(min_dist, dist_xy_at_min, dz_at_min):
    """球未侵入の最接近点を水平／降下の成分で分類する。

    分類は次の順に排他的。到達不足（最接近距離 > 0.06 m）、
    水平ブロック、降下ブロック、両成分ブロック、境界的ミス。
    """
    adz = abs(dz_at_min)
    if min_dist > REACH_LINE_M:
        return 'reach_shortfall'
    if dist_xy_at_min > SPHERE_RADIUS_M and adz <= SPHERE_RADIUS_M:
        return 'horizontal_block'
    if adz > SPHERE_RADIUS_M and dist_xy_at_min <= SPHERE_RADIUS_M:
        return 'descent_block'
    if dist_xy_at_min > SPHERE_RADIUS_M and adz > SPHERE_RADIUS_M:
        return 'both_block'
    return 'marginal_miss'


def _trace_columns(result):
    if 'trace' not in result:
        raise ValueError('trace がありません')
    trace = result['trace']
    if not isinstance(trace, dict):
        raise ValueError('trace は辞書である必要があります')

    columns = []
    for name in ('dist', 'dist_xy', 'dz'):
        if name not in trace:
            raise ValueError(f'trace.{name} がありません')
        try:
            column = np.asarray(trace[name], dtype=float)
        except (TypeError, ValueError, OverflowError) as e:
            raise ValueError(f'trace.{name} を数値列に変換できません') from e
        if column.ndim != 1:
            raise ValueError(f'trace.{name} は1次元である必要があります')
        if not column.size:
            raise ValueError(f'trace.{name} が空です')
        if columns and column.size != columns[0].size:
            raise ValueError(f'trace.{name} と trace.dist の列長が不一致です')
        if not np.isfinite(column).all():
            raise ValueError(f'trace.{name} に非有限値があります')
        columns.append(column)
    return columns


def _base_record(result, columns):
    dist, dist_xy, dz = columns
    t_min = int(np.argmin(dist))
    return {
        'index': result['index'],
        'success': bool(result['success']),
        'failure_stage': result['failure_stage'],
        'steps': int(result['steps']),
        'min_dist': float(dist[t_min]),
        'dist_xy_at_min': float(dist_xy[t_min]),
        'dz_at_min': float(dz[t_min]),
        'grasp_step': next(
            (g['step'] for g in result['grasp_events']
             if g['attached_after']),
            None),
        'record': None,
    }


def _add_standard_record(result, columns, rec):
    _, dist_xy, dz = columns
    rel = np.column_stack([dist_xy, np.zeros(len(dz)), dz])
    close_steps = [g['step'] for g in result['grasp_events']]
    rec['record'] = standard_episode_record(
        rel, close_steps, rec['grasp_step'])


def episode_record(result):
    """トレース JSON の1件を標準記録つきの集計用レコードへ変換する。"""
    columns = _trace_columns(result)
    rec = _base_record(result, columns)
    _add_standard_record(result, columns, rec)
    return rec


def load_episode_records(path):
    """トレース JSON を読み、(レコード列, 異常列) を返す。

    ValueError になった件は異常列に理由を記録する。
    基礎レコードを作れない件は集計対象から外し、標準記録のみ
    作れない件は record を None として集計対象に残す。
    """
    with open(path) as f:
        results = json.load(f)['results']
    records, anomalies = [], []
    for r in results:
        try:
            columns = _trace_columns(r)
            rec = _base_record(r, columns)
            records.append(rec)
            _add_standard_record(r, columns, rec)
        except ValueError as e:
            anomalies.append({'index': r['index'], 'error': str(e)})
    return records, anomalies


def _median(values):
    return float(np.median(values)) if len(values) else None


def _counts(values):
    out = {}
    for v in values:
        out[v] = out.get(v, 0) + 1
    return out


def summarize(records):
    """レコード列からファネル・失敗分類・接近分類を集計する。"""
    std = [r['record'] for r in records if r['record'] is not None]
    min_dists = [r['min_dist'] for r in records]
    closed = [r['first_close_event'] for r in std
              if r['first_close_event'] is not None]
    grasped = [r for r in records if r['grasp_step'] is not None]
    post_grasp = [r for r in grasped if not r['success']]
    never = [r for r in records if r['min_dist'] > SPHERE_RADIUS_M]
    success = sum(1 for r in records if r['success'])
    return {
        'episodes': len(records),
        'task_success': success,
        'failure_stage': _counts(
            r['failure_stage'] for r in records if not r['success']),
        'mean_steps': (
            float(np.mean([r['steps'] for r in records]))
            if records else None),
        'funnel': {
            'reached_0.06m': sum(
                1 for d in min_dists if d <= REACH_LINE_M),
            'sphere_entered': sum(
                1 for r in std if r['sphere']['entered']),
            'closed_inside_sphere': sum(
                1 for r in std
                if r['close_timing_class'] == 'closed_inside'),
            'grasped': len(grasped),
            'task_success': success,
        },
        'episodes_with_close_event': len(closed),
        'close_timing_class': _counts(
            r['close_timing_class'] for r in std),
        'grasp_failure_class': _counts(
            r['grasp_failure_class'] for r in std
            if r['grasp_failure_class'] is not None),
        'min_dist': {
            'median': _median(min_dists),
            'within_0.03m': sum(
                1 for d in min_dists if d <= SPHERE_RADIUS_M),
            'within_0.05m': sum(1 for d in min_dists if d <= 0.05),
        },
        'first_close_dist': {
            'median_3d': _median([e['dist_m'] for e in closed]),
            'median_dz': _median([e['dz'] for e in closed]),
            'median_horizontal': _median(
                [float(np.hypot(e['dx'], e['dy'])) for e in closed]),
        },
        'post_grasp': {
            'grasped': len(grasped),
            'failed_after_grasp': len(post_grasp),
            'failure_stage': _counts(
                r['failure_stage'] for r in post_grasp),
            'conversion_rate': (
                (len(grasped) - len(post_grasp)) / len(grasped)
                if grasped else None),
        },
        'approach_class_never_entered': _counts(
            classify_approach(
                r['min_dist'], r['dist_xy_at_min'], r['dz_at_min'])
            for r in never),
    }


def paired_summary(records, other):
    """2つのレコード列の成功の重なりと閉イベント距離の対ペア比較。

    最初の閉イベント距離は、両方で閉イベントがあった件のみで
    集計する（従来の診断コピーと同じ物差し）。
    """
    by = {r['index']: r for r in records}
    by_o = {r['index']: r for r in other}
    idx = sorted(set(by) & set(by_o))
    pairs = []
    for i in idx:
        a, b = by[i]['record'], by_o[i]['record']
        if a is None or b is None:
            continue
        fa, fb = a['first_close_event'], b['first_close_event']
        if fa is not None and fb is not None:
            pairs.append((fa, fb))
    diffs = [a['dist_m'] - b['dist_m'] for a, b in pairs]

    def horiz(e):
        return float(np.hypot(e['dx'], e['dy']))

    return {
        'n_pairs': len(idx),
        'success_both': sum(
            1 for i in idx if by[i]['success'] and by_o[i]['success']),
        'success_only_first': sum(
            1 for i in idx
            if by[i]['success'] and not by_o[i]['success']),
        'success_only_second': sum(
            1 for i in idx
            if not by[i]['success'] and by_o[i]['success']),
        'success_neither': sum(
            1 for i in idx
            if not by[i]['success'] and not by_o[i]['success']),
        'both_closed_n': len(pairs),
        'first_close_dist': {
            'median_3d_first': _median([a['dist_m'] for a, _ in pairs]),
            'median_3d_second': _median([b['dist_m'] for _, b in pairs]),
            'median_dz_first': _median([a['dz'] for a, _ in pairs]),
            'median_dz_second': _median([b['dz'] for _, b in pairs]),
            'median_horizontal_first': _median(
                [horiz(a) for a, _ in pairs]),
            'median_horizontal_second': _median(
                [horiz(b) for _, b in pairs]),
            'paired_diff_median': _median(diffs),
            'paired_diff_mean': (
                float(np.mean(diffs)) if diffs else None),
        },
    }


def main(argv=None):
    import argparse
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        'traces', nargs='+',
        help='トレース JSON（2件まで。2件目は対ペア比較の相手）')
    parser.add_argument('--out', help='集計結果 JSON の出力先')
    args = parser.parse_args(argv)
    if len(args.traces) > 2:
        parser.error('トレースは2件までです')
    out = {}
    loaded = []
    for i, path in enumerate(args.traces):
        records, anomalies = load_episode_records(path)
        loaded.append(records)
        key = 'summary' if i == 0 else 'summary_second'
        out[key] = summarize(records)
        out[key]['anomalies'] = anomalies
    if len(loaded) == 2:
        out['paired'] = paired_summary(loaded[0], loaded[1])
    text = json.dumps(out, indent=2, ensure_ascii=False)
    if args.out:
        with open(args.out, 'w') as f:
            f.write(text + '\n')
    print(text)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
