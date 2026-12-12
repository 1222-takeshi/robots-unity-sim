#!/usr/bin/env python3
"""屋内測位基準に沿って記録済み run の自己位置推定誤差を集計する。

使い方:
    eval_localization.py --unit <判定単位の名前> [--config <推定構成>]
        --estimate <推定 CSV> --truth <真値 CSV> --stops <停止点 CSV>
        [--segments <区間 CSV>] [--corrections <補正 CSV>] [--holds <保持区間 CSV>]
        [--out <出力ディレクトリ>]

入力はすべて CSV で、推定・真値の系列は 2 輪の eval_odom と同じ形式
（record_odom.py / record_truth.py の出力 `sec,nanosec,x,y,yaw`。真値は
mock_pico の truth.csv 形式 `t_mono,t_virt,x,y,yaw_unwrapped,...` も可。
時刻系は推定と真値で共有されている前提）。

    --stops       停止点の定義。ヘッダ `t`（共有時刻系の秒）必須、
                  `goal_x,goal_y,goal_yaw`（到達誤差用、任意）と
                  `condition`（環境条件別の切り口用、任意）を持てる。
    --segments    補正の効かない区間の定義。ヘッダ `start,end`。
    --corrections 補正イベント（F2）。ヘッダ `t`。停止点を補正直後／
                  補正直前に切り分け、補正間隔をドリフト区間として
                  自動で取り出す。
    --holds       静止・保持区間（F1）。ヘッダ `start,end`。距離あたりに
                  換算できないため、副基準の量とは分けて参考として記録する。

--estimate / --truth / --stops は同じ組を繰り返し指定でき、複数 run の
停止点を判定単位の単位で合算する（区間類も組ごとに繰り返し、無い組は
`-` を指定する）。

集計と判定は屋内測位基準（indoor-localization-criterion-2026-12-04.md、
2026-12-04 に確定）に従う。

- 主基準（基準 §5）: 判定単位ごとに全停止点の推定誤差を集計し、位置誤差は
  95 パーセンタイル 0.05 m 以下かつ最大値 0.10 m 以下、向き誤差は
  95 パーセンタイル 3 度以下で判定する。到達誤差も停止点で同じ統計量で
  集計し、同じ形で判定する（基準 §1 の解釈）。向き誤差の最大値は参考と
  して併記する。
- 副基準（基準 §6）: ドリフトは「補正の効かない区間における距離あたりの
  推定誤差の増加」。合格線の数値は未決定のため、副基準は測定値の記録
  までとし、主基準の判定結果と併記したうえで全体の合否は保留として
  記録する。合格は主基準と副基準の両方を満たす形であることは確定済みで、
  数値が決まった時点で全体の合否を判定する。
- 前提: 真値と推定で同じ観測を共有しないこと（基準 §3）。本スクリプトは
  与えられた系列同士の誤差を計算するのみで、観測の由来は入力側の責任
  とする。推定と真値は同一フレームで表されている前提（sim の真値、
  実機の絶対真値）。eval_odom のようなアンカー除去は行わない。

終了コード: 0 = 集計完了（主基準の判定結果はデータとして記録する）、
1 = 入力・IO エラー、2 = 集計不能（対応サンプルなし、使える停止点なし）。
"""
import argparse
import bisect
import json
import math
from pathlib import Path
import statistics
import sys


# 屋内測位基準 §5（主基準）の確定値。新規の合格線ではなく、確定した
# 基準の数値そのものをここに置く。
POS_P95_LIMIT_M = 0.05
POS_MAX_LIMIT_M = 0.10
YAW_P95_LIMIT_DEG = 3.0

# 運用上の既定値（判定の閾値ではない）: 停止点・推定サンプルと真値
# サンプルを対応づけるときの時刻差の上限。eval_odom の既定値に揃える。
DEFAULT_MATCH_TOLERANCE = 0.05  # s


def wrap_angle(angle):
    """角度を (-pi, pi] に畳む。"""
    wrapped = (angle + math.pi) % (2.0 * math.pi) - math.pi
    return math.pi if wrapped == -math.pi else wrapped


def percentile(values, p):
    """線形補間によるパーセンタイル（numpy の既定方法と同じ）。"""
    if not values:
        return None
    ordered = sorted(values)
    if len(ordered) == 1:
        return ordered[0]
    rank = (p / 100.0) * (len(ordered) - 1)
    low = math.floor(rank)
    high = math.ceil(rank)
    if low == high:
        return ordered[int(rank)]
    return ordered[low] * (high - rank) + ordered[high] * (rank - low)


def stats_block(values, with_p95=False):
    """誤差列の統計 {count, mean, rms, max[, p95]}。空なら count 0 で他は None。"""
    if not values:
        block = dict(count=0, mean=None, rms=None, max=None)
        if with_p95:
            block['p95'] = None
        return block
    block = dict(
        count=len(values),
        mean=statistics.fmean(values),
        rms=math.sqrt(statistics.fmean([v * v for v in values])),
        max=max(values),
    )
    if with_p95:
        block['p95'] = percentile(values, 95.0)
    return block


def load_series_csv(path):
    """(t, x, y, yaw) の系列を読む。eval_odom と同じ 2 形式に対応する。

    `sec,nanosec,x,y,yaw` 形式と、mock_pico の `t_mono,t_virt,...` 形式
    （時刻は t_virt 列）。yaw は記録どおり（wrap 済みでもよい）。
    """
    series = []
    with open(path, encoding='utf-8') as f:
        header = f.readline()
        if header.startswith('sec,nanosec,x,y,yaw'):
            for line in f:
                parts = line.strip().split(',')
                if len(parts) != 5:
                    continue
                sec, nanosec, x, y, yaw = parts
                series.append((int(sec) + int(nanosec) / 1e9,
                               float(x), float(y), float(yaw)))
        elif header.startswith('t_mono,t_virt'):
            for line in f:
                parts = line.strip().split(',')
                if len(parts) < 5:
                    continue
                series.append((float(parts[1]), float(parts[2]),
                               float(parts[3]), float(parts[4])))
        else:
            raise ValueError(f'{path}: 未対応のヘッダ {header.strip()!r}')
    series.sort(key=lambda row: row[0])
    return series


def load_stops_csv(path):
    """停止点 [{t, goal, condition}] を読む。goal は (x, y, yaw|None) か None。"""
    stops = []
    with open(path, encoding='utf-8') as f:
        header = [h.strip() for h in f.readline().strip().split(',')]
        if 't' not in header:
            raise ValueError(f'{path}: ヘッダに t がありません: {header}')
        col = {name: i for i, name in enumerate(header)}

        def get(parts, name):
            if name not in col or col[name] >= len(parts):
                return None
            value = parts[col[name]].strip()
            return value if value != '' else None

        for line in f:
            parts = line.strip().split(',')
            if not parts or get(parts, 't') is None:
                continue
            goal = None
            if get(parts, 'goal_x') is not None and get(parts, 'goal_y') is not None:
                goal_yaw = get(parts, 'goal_yaw')
                goal = (float(get(parts, 'goal_x')), float(get(parts, 'goal_y')),
                        float(goal_yaw) if goal_yaw is not None else None)
            stops.append(dict(t=float(get(parts, 't')), goal=goal,
                              condition=get(parts, 'condition')))
    stops.sort(key=lambda stop: stop['t'])
    return stops


def load_intervals_csv(path, first, second):
    """(start, end, condition) の区間列を読む。condition 列は任意。"""
    intervals = []
    with open(path, encoding='utf-8') as f:
        header = [h.strip() for h in f.readline().strip().split(',')]
        if header[:2] != [first, second]:
            raise ValueError(f'{path}: 未対応のヘッダ {header}')
        for line in f:
            parts = line.strip().split(',')
            if len(parts) < 2:
                continue
            start, end = float(parts[0]), float(parts[1])
            if not start < end:
                raise ValueError(f'{path}: 区間は start < end が必要です: {line.strip()!r}')
            condition = (parts[2].strip()
                         if len(parts) > 2 and parts[2].strip() else None)
            intervals.append((start, end, condition))
    intervals.sort()
    return intervals


def load_times_csv(path):
    """時刻列（ヘッダ `t`）を読む。"""
    times = []
    with open(path, encoding='utf-8') as f:
        header = f.readline()
        if header.split(',')[0].strip() != 't':
            raise ValueError(f'{path}: 未対応のヘッダ {header.strip()!r}')
        for line in f:
            parts = line.strip().split(',')
            if len(parts) != 1 or parts[0] == '':
                continue
            times.append(float(parts[0]))
    times.sort()
    return times


def nearest_sample(series, times, t, tolerance):
    """時刻 t に最も近いサンプルを返す。tolerance を超えたら None。"""
    if not series:
        return None
    index = bisect.bisect_left(times, t)
    best = None
    best_gap = None
    for candidate in (index - 1, index):
        if 0 <= candidate < len(series):
            gap = abs(times[candidate] - t)
            if best_gap is None or gap < best_gap:
                best = series[candidate]
                best_gap = gap
    if best is not None and best_gap <= tolerance:
        return best
    return None


def match_samples(estimate, truth, tolerance):
    """推定の各サンプルに最も近い真値サンプルを対応づける。

    [(t, est_pose, truth_pose)] を推定の時刻順に返す（eval_odom と同じ
    対応づけ）。tolerance を超えた推定サンプルは落とす。
    """
    if not truth:
        return []
    truth_times = [row[0] for row in truth]
    matched = []
    for row in estimate:
        found = nearest_sample(truth, truth_times, row[0], tolerance)
        if found is not None:
            matched.append((row[0], (row[1], row[2], row[3]),
                            (found[1], found[2], found[3])))
    return matched


def pose_error(est_pose, truth_pose):
    """(位置誤差 [m], 向き誤差 [rad, 絶対値])。"""
    return (math.hypot(est_pose[0] - truth_pose[0], est_pose[1] - truth_pose[1]),
            abs(wrap_angle(est_pose[2] - truth_pose[2])))


def evaluate_stops(estimate, truth, stops, tolerance):
    """停止点ごとの誤差を求める。対応づけできない停止点は数だけ数える。"""
    est_times = [row[0] for row in estimate]
    truth_times = [row[0] for row in truth]
    points = []
    unmatched = 0
    for stop in stops:
        est = nearest_sample(estimate, est_times, stop['t'], tolerance)
        tru = nearest_sample(truth, truth_times, stop['t'], tolerance)
        if est is None or tru is None:
            unmatched += 1
            continue
        pos, yaw = pose_error((est[1], est[2], est[3]), (tru[1], tru[2], tru[3]))
        point = dict(t=stop['t'], est_t=est[0], truth_t=tru[0],
                     pos_error_m=pos, yaw_error_deg=math.degrees(yaw),
                     condition=stop['condition'])
        if stop['goal'] is not None:
            goal_x, goal_y, goal_yaw = stop['goal']
            point['arrival_pos_error_m'] = math.hypot(tru[1] - goal_x, tru[2] - goal_y)
            if goal_yaw is not None:
                point['arrival_yaw_error_deg'] = math.degrees(
                    abs(wrap_angle(tru[3] - goal_yaw)))
        points.append(point)
    return points, unmatched


def judge_main(points, prefix=''):
    """停止点の誤差列に対する主基準（基準 §5）の判定を組み立てる。"""
    pos = stats_block([p[f'{prefix}pos_error_m'] for p in points], with_p95=True)
    yaw = stats_block([p[f'{prefix}yaw_error_deg'] for p in points
                       if f'{prefix}yaw_error_deg' in p], with_p95=True)
    if not points:
        return dict(position=pos, yaw=yaw, position_pass=None,
                    yaw_pass=None, **{'pass': None})
    position_pass = pos['p95'] <= POS_P95_LIMIT_M and pos['max'] <= POS_MAX_LIMIT_M
    yaw_pass = yaw['p95'] <= YAW_P95_LIMIT_DEG if yaw['count'] else None
    overall = position_pass and (yaw_pass is not False)
    return dict(position=pos, yaw=yaw, position_pass=position_pass,
                yaw_pass=yaw_pass, **{'pass': overall})


def classify_f2(points, corrections):
    """F2 の切り口: 各停止点に補正直後／補正直前の印をつける。

    補正直後 = ある補正時刻以降で最初の停止点。補正直前 = ある補正時刻
    より前で最後の停止点。両方に該当する停止点もありうる。
    """
    for point in points:
        point['f2_after_correction'] = any(
            c <= point['t'] and not any(
                c <= other['t'] < point['t'] for other in points)
            for c in corrections)
        point['f2_before_correction'] = any(
            point['t'] < c and not any(
                point['t'] < other['t'] < c for other in points)
            for c in corrections)
    return points


def evaluate_segment(matched, start, end, condition=None):
    """区間 [start, end] のドリフト測定値を求める。材料がなければ None。

    距離は区間内の真値の経路長。誤差増加は区間の最初と最後の対応
    サンプルの位置誤差の差。旋回量（真値の yaw 変化の絶対値の累積）も
    材料として記録する。
    """
    inside = [entry for entry in matched if start <= entry[0] <= end]
    if len(inside) < 2:
        return None
    distance = 0.0
    turns_rad = 0.0
    for (_, _, prev), (_, _, cur) in zip(inside, inside[1:]):
        distance += math.hypot(cur[0] - prev[0], cur[1] - prev[1])
        turns_rad += abs(wrap_angle(cur[2] - prev[2]))
    err_start, yaw_start = pose_error(inside[0][1], inside[0][2])
    err_end, yaw_end = pose_error(inside[-1][1], inside[-1][2])
    return dict(
        start=start, end=end, samples=len(inside), condition=condition,
        distance_m=distance,
        error_start_m=err_start, error_end_m=err_end,
        growth_m_per_m=(err_end - err_start) / distance if distance > 0 else None,
        turns=turns_rad / math.tau,
        yaw_error_growth_deg_per_turn=(
            math.degrees(yaw_end - yaw_start) / (turns_rad / math.tau)
            if turns_rad > 0 else None),
    )


def evaluate_hold(matched, start, end, condition=None):
    """保持区間のドリフト（参考記録）。距離あたりに換算しない。"""
    inside = [entry for entry in matched if start <= entry[0] <= end]
    if len(inside) < 2:
        return None
    err_start, yaw_start = pose_error(inside[0][1], inside[0][2])
    err_end, yaw_end = pose_error(inside[-1][1], inside[-1][2])
    duration = inside[-1][0] - inside[0][0]
    return dict(
        start=start, end=end, samples=len(inside), condition=condition,
        duration_s=duration,
        error_start_m=err_start, error_end_m=err_end,
        pos_change_m=err_end - err_start,
        pos_change_m_per_s=(err_end - err_start) / duration if duration > 0 else None,
        yaw_change_deg=math.degrees(yaw_end - yaw_start),
    )


def aggregate(run_inputs, unit_label, config, tolerance):
    """判定単位全体の集計結果を組み立てる。

    run_inputs は run ごとの dict（estimate, truth, stops, segments,
    corrections, holds の系列・定義）。停止点は run をまたいで合算し、
    ドリフト区間と保持区間は run ごとに測って並べる。
    """
    all_points = []
    unmatched_stops = 0
    trajectory_pos = []
    trajectory_yaw = []
    total_matched = 0
    drift_segments = []
    holds = []
    inputs_summary = []
    has_corrections = False

    for run in run_inputs:
        matched = match_samples(run['estimate'], run['truth'], tolerance)
        total_matched += len(matched)
        for _, est_pose, truth_pose in matched:
            pos, yaw = pose_error(est_pose, truth_pose)
            trajectory_pos.append(pos)
            trajectory_yaw.append(yaw)

        points, unmatched = evaluate_stops(
            run['estimate'], run['truth'], run['stops'], tolerance)
        unmatched_stops += unmatched
        if run['corrections']:
            has_corrections = True
            points = classify_f2(points, run['corrections'])
            # F2 では補正間隔がそのまま補正の効かない区間に相当する。
            for c_start, c_end in zip(run['corrections'], run['corrections'][1:]):
                segment = evaluate_segment(matched, c_start, c_end)
                if segment is not None:
                    segment['source'] = 'f2_correction_interval'
                    drift_segments.append(segment)
        all_points.extend(points)

        for start, end, condition in run['segments']:
            segment = evaluate_segment(matched, start, end, condition)
            if segment is not None:
                segment['source'] = 'given'
                drift_segments.append(segment)
        for start, end, condition in run['holds']:
            hold = evaluate_hold(matched, start, end, condition)
            if hold is not None:
                holds.append(hold)
        inputs_summary.append(dict(
            estimate_samples=len(run['estimate']), truth_samples=len(run['truth']),
            matched_samples=len(matched), stops=len(run['stops'])))

    estimation = judge_main(all_points)
    arrival_points = [p for p in all_points if 'arrival_pos_error_m' in p]
    arrival = judge_main(arrival_points, prefix='arrival_') if arrival_points else None

    slices = None
    if has_corrections:
        slices = dict(
            after_correction=judge_main(
                [p for p in all_points if p.get('f2_after_correction')]),
            before_correction=judge_main(
                [p for p in all_points if p.get('f2_before_correction')]),
        )
    conditions = sorted({p['condition'] for p in all_points if p['condition']})
    by_condition = None
    if conditions:
        by_condition = {name: judge_main(
            [p for p in all_points if p['condition'] == name]) for name in conditions}

    growths = [s['growth_m_per_m'] for s in drift_segments
               if s['growth_m_per_m'] is not None]
    main_pass = estimation['pass']
    if arrival is not None and arrival['pass'] is not None:
        main_pass = main_pass and arrival['pass']

    return dict(
        unit=dict(label=unit_label, config=config),
        criterion=dict(
            document='indoor-localization-criterion-2026-12-04.md',
            main=dict(pos_p95_limit_m=POS_P95_LIMIT_M,
                      pos_max_limit_m=POS_MAX_LIMIT_M,
                      yaw_p95_limit_deg=YAW_P95_LIMIT_DEG),
            sub_threshold=None,
        ),
        inputs=inputs_summary,
        matched_samples=total_matched,
        trajectory=dict(
            position_error_m=stats_block(trajectory_pos),
            yaw_error_rms_rad=(math.sqrt(statistics.fmean(
                [v * v for v in trajectory_yaw])) if trajectory_yaw else None),
            yaw_error_max_deg=(math.degrees(max(trajectory_yaw))
                               if trajectory_yaw else None),
        ),
        stops=dict(
            count=len(all_points), unmatched=unmatched_stops,
            estimation_error=estimation,
            arrival_error=arrival,
            slices=slices,
            by_condition=by_condition,
            points=all_points,
        ),
        drift=dict(
            segments=drift_segments,
            growth_m_per_m=(dict(max=max(growths),
                                 median=statistics.median(growths))
                            if growths else None),
            threshold=None,
            **{'pass': None},
        ),
        holds=holds,
        main_pass=main_pass,
        overall_pass=None,
        overall_status='保留（副基準の合格線の数値が未決定のため）',
    )


def summary(result):
    unit = result['unit']
    lines = ['# 屋内測位基準の集計結果', '',
             f'判定単位 **{unit["label"]}**（推定構成 {unit["config"]}）', '']
    traj = result['trajectory']
    pos = traj['position_error_m']
    lines.append(
        f'- 軌跡全体（参考）: 対応サンプル {result["matched_samples"]} 件、'
        f'位置誤差 RMS {pos["rms"]:.4f} m / 最大 {pos["max"]:.4f} m、'
        f'向き誤差 RMS {traj["yaw_error_rms_rad"]:.4f} rad')
    stops = result['stops']
    est = stops['estimation_error']
    lines.append(
        f'- 停止点 {stops["count"]} 件（対応づけ不能 {stops["unmatched"]} 件）')
    lines.append(
        f'- 推定誤差（停止点）: 位置 95 パーセンタイル {est["position"]["p95"]:.4f} m / '
        f'最大 {est["position"]["max"]:.4f} m、向き 95 パーセンタイル '
        f'{est["yaw"]["p95"]:.2f} 度（最大 {est["yaw"]["max"]:.2f} 度）')
    if stops['arrival_error'] is not None:
        arr = stops['arrival_error']
        lines.append(
            f'- 到達誤差（停止点）: 位置 95 パーセンタイル {arr["position"]["p95"]:.4f} m / '
            f'最大 {arr["position"]["max"]:.4f} m')
    lines.append(
        f'- 主基準の判定: {"合格" if result["main_pass"] else "不合格"}'
        f'（位置 {"合格" if est["position_pass"] else "不合格"} / '
        f'向き {"合格" if est["yaw_pass"] else "不合格"}）')
    drift = result['drift']
    if drift['segments'] and drift['growth_m_per_m'] is not None:
        lines.append(
            f'- 副基準（ドリフト）: 区間 {len(drift["segments"])} 件、'
            f'距離あたりの誤差増加は最大 {drift["growth_m_per_m"]["max"]:.6f} m/m'
            f'（合格線の数値は未決定のため測定値の記録まで）')
    elif drift['segments']:
        lines.append(
            f'- 副基準（ドリフト）: 区間 {len(drift["segments"])} 件'
            f'（距離が取れた区間なし。合格線の数値は未決定のため測定値の記録まで）')
    else:
        lines.append('- 副基準（ドリフト）: 測定区間なし')
    if result['holds']:
        lines.append(f'- 保持区間のドリフト（参考）: {len(result["holds"])} 区間')
    lines.append(f'- 全体の合否: {result["overall_status"]}')
    return '\n'.join(lines) + '\n'


def parse_args(argv=None):
    parser = argparse.ArgumentParser(
        description='屋内測位基準に沿って記録済み run の推定誤差を集計する')
    parser.add_argument('--unit', required=True, help='判定単位の名前（ロボット個体 × 推定構成）')
    parser.add_argument('--config', default=None, help='推定構成のラベル（F0〜F4 等）')
    parser.add_argument('--estimate', action='append', required=True,
                        help='推定系列の CSV（run ごとに繰り返す）')
    parser.add_argument('--truth', action='append', required=True,
                        help='真値系列の CSV（--estimate と同じ順で繰り返す）')
    parser.add_argument('--stops', action='append', required=True,
                        help='停止点定義の CSV（--estimate と同じ順で繰り返す）')
    parser.add_argument('--segments', action='append', default=[],
                        help='補正の効かない区間の CSV（run ごとに繰り返す。無い run は - ）')
    parser.add_argument('--corrections', action='append', default=[],
                        help='補正イベント時刻の CSV（F2。run ごとに繰り返す。無い run は - ）')
    parser.add_argument('--holds', action='append', default=[],
                        help='保持区間の CSV（run ごとに繰り返す。無い run は - ）')
    parser.add_argument('--match-tolerance', type=float,
                        default=DEFAULT_MATCH_TOLERANCE,
                        help=f'対応づけの時刻差の上限 [s]（既定 {DEFAULT_MATCH_TOLERANCE}）')
    parser.add_argument('--out', type=Path,
                        help='出力ディレクトリ（result.json と summary.md を書く）')
    return parser.parse_args(argv)


def load_run_inputs(args):
    count = len(args.estimate)
    if len(args.truth) != count or len(args.stops) != count:
        raise ValueError('--estimate / --truth / --stops の指定回数が揃っていません')

    def aligned(values, name):
        if not values:
            return [None] * count
        if len(values) != count:
            raise ValueError(f'--{name} の指定回数は run の数（{count}）に揃えてください')
        return [None if value == '-' else value for value in values]

    segments = aligned(args.segments, 'segments')
    corrections = aligned(args.corrections, 'corrections')
    holds = aligned(args.holds, 'holds')
    runs = []
    for i in range(count):
        runs.append(dict(
            estimate=load_series_csv(args.estimate[i]),
            truth=load_series_csv(args.truth[i]),
            stops=load_stops_csv(args.stops[i]),
            segments=(load_intervals_csv(segments[i], 'start', 'end')
                      if segments[i] else []),
            corrections=(load_times_csv(corrections[i]) if corrections[i] else []),
            holds=(load_intervals_csv(holds[i], 'start', 'end') if holds[i] else []),
        ))
    return runs


def main(argv=None):
    args = parse_args(argv)
    try:
        runs = load_run_inputs(args)
        result = aggregate(runs, args.unit, args.config, args.match_tolerance)
    except (OSError, ValueError, KeyError) as error:
        print(f'エラー: {error}', file=sys.stderr)
        return 1
    if result['matched_samples'] == 0 or result['stops']['count'] == 0:
        print('警告: 対応サンプルまたは使える停止点がありません', file=sys.stderr)
        return 2
    text = summary(result)
    print(text, end='')
    if args.out:
        try:
            args.out.mkdir(parents=True)
            (args.out / 'result.json').write_text(
                json.dumps(result, ensure_ascii=False, indent=2,
                           allow_nan=False) + '\n',
                encoding='utf-8')
            (args.out / 'summary.md').write_text(text, encoding='utf-8')
        except OSError as error:
            print(f'エラー: 出力を書けません: {error}', file=sys.stderr)
            return 1
    return 0


if __name__ == '__main__':
    sys.exit(main())
