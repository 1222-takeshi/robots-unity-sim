#!/usr/bin/env python3
"""T1／T2 シナリオ雛形の記録から屋内測位基準の集計入力を作る。

使い方:
    prepare_scenario_inputs.py t1 --arrival-result <到達検証の結果 JSON>
        --arrival-truth <真値サイドカー CSV> --out-dir <出力ディレクトリ>
    prepare_scenario_inputs.py t2 --phases <phases.json>
        --out-dir <出力ディレクトリ>
    prepare_scenario_inputs.py map-pose --map-pose <map_pose.csv>
        --out <推定 CSV>

シナリオ雛形（tools/sim2real/scenarios/t1_arrival.yaml /
t2_laps.yaml、docs/sim2real/scenario_templates.md）の実行補助。
既存ハーネス（diff-drive-robot の到達検証・地図化走行）の記録を、
屋内測位基準の集計スクリプト（eval_localization.py）の入力形式へ
変換する。ROS は不要で、判定は行わない（変換のみ）。

- t1: 到達検証（verify_arrival）の結果 JSON と真値サイドカー
  （<output>_truth.csv、trial 列付き）から、停止点 CSV と真値 CSV
  （trial 列を除いた eval_localization の真値形式）を作る。停止点は
  採点対象かつ測定有効な試行の終了時刻（結果 JSON の
  timing.end_stamp_s。無い場合はサイドカーの当該 trial の最終
  スタンプ）と、その試行の目標（goal_x, goal_y, goal_yaw）。
  制約確認試行（constraint）と測定無効の試行は停止点に入れず、
  件数だけ報告する。
- t2: 地図化走行（drive_mapping）の phases.json から、停止点 CSV
  と区間 CSV を作る。停止点は goto 区間の終了（目標はその
  ウェイポイント）と最終 align 区間の終了（目標は原点・yaw 0）。
  区間は周回（lap）単位で、lap*_start キーがあればそれを使い、
  無ければ区間列の構造（spin 区間の開始が周回の開始）から求める。
  周回区間が副基準（ドリフト）の材料になる。
- map-pose: record_map_pose.py の map_pose.csv（最適化後姿勢の
  opt_* 列）から、eval_localization の推定系列形式
  （sec,nanosec,x,y,yaw）の CSV を作る。構成 F3 の推定系列用。

終了コード: 0 = 変換完了、1 = 入力・IO エラー。
"""
import argparse
import csv
import json
from pathlib import Path
import sys


def fmt(value):
    """CSV 用の数値表記（float は往復可能な最短表記）。"""
    if value is None:
        return ''
    if isinstance(value, int):
        return str(value)
    return repr(float(value))


def write_stops_csv(path, stops):
    """停止点 [{t, goal, condition}] を eval_localization の形式で書く。"""
    with open(path, 'w', encoding='utf-8', newline='') as f:
        writer = csv.writer(f)
        writer.writerow(['t', 'goal_x', 'goal_y', 'goal_yaw', 'condition'])
        for stop in stops:
            goal = stop['goal']
            writer.writerow([
                fmt(stop['t']),
                fmt(goal[0]) if goal else '',
                fmt(goal[1]) if goal else '',
                fmt(goal[2]) if goal and goal[2] is not None else '',
                stop['condition'] or '',
            ])


def write_segments_csv(path, segments):
    """区間 [(start, end)] を eval_localization の形式で書く。"""
    with open(path, 'w', encoding='utf-8', newline='') as f:
        writer = csv.writer(f)
        writer.writerow(['start', 'end'])
        for start, end in segments:
            writer.writerow([fmt(start), fmt(end)])


def write_series_csv(path, rows):
    """(sec, nanosec, x, y, yaw) の列を eval_localization の形式で書く。"""
    with open(path, 'w', encoding='utf-8', newline='') as f:
        writer = csv.writer(f)
        writer.writerow(['sec', 'nanosec', 'x', 'y', 'yaw'])
        writer.writerows(rows)


def load_arrival_truth(path):
    """真値サイドカーを読む。

    (trial ごとの最終スタンプ, trial 列を除いた系列の列) を返す。
    列は元の sec / nanosec の整数表記のまま保持する。
    """
    last_stamp = {}
    rows = []
    with open(path, encoding='utf-8', newline='') as f:
        reader = csv.reader(f)
        header = next(reader)
        if header[:6] != ['trial', 'sec', 'nanosec', 'x', 'y', 'yaw']:
            raise ValueError(f'{path}: 未対応のヘッダ {header}')
        for row in reader:
            if len(row) < 6:
                continue
            trial = int(row[0])
            stamp = int(row[1]) + int(row[2]) / 1e9
            if trial not in last_stamp or stamp > last_stamp[trial]:
                last_stamp[trial] = stamp
            rows.append(row[1:6])
    return last_stamp, rows


def t1_stops(payload, last_stamp):
    """到達検証の結果から停止点を作る。(stops, skipped) を返す。

    skipped は {'constraint': n, 'invalid': n, 'no_timing': n}。
    試行の index は結果 JSON の trials の並び（1 始まり）で、
    サイドカーの trial 列と対応する。
    """
    stops = []
    skipped = dict(constraint=0, invalid=0, no_timing=0)
    for position, trial in enumerate(payload.get('trials', []), start=1):
        if trial.get('constraint'):
            skipped['constraint'] += 1
            continue
        if not trial.get('valid', True):
            skipped['invalid'] += 1
            continue
        index = trial.get('index', position)
        timing = trial.get('timing') or {}
        end = timing.get('end_stamp_s')
        if end is None:
            end = last_stamp.get(index)
        if end is None:
            skipped['no_timing'] += 1
            continue
        goal = trial['goal']
        stops.append(dict(
            t=float(end),
            goal=(float(goal['x']), float(goal['y']),
                  float(goal['yaw']) if goal.get('yaw') is not None else None),
            condition=None))
    stops.sort(key=lambda stop: stop['t'])
    return stops, skipped


def lap_intervals(phases):
    """phases.json から周回区間 [(start, end)] を求める。

    lap*_start キーがあればそれを使い、無ければ区間列の構造から
    求める（spin 区間の開始＝周回の開始で、区間の開始時刻は直前の
    区間の終了時刻）。
    """
    lap_starts = []
    if phases.get('lap1_start') is not None:
        lap_starts.append(float(phases['lap1_start']))
        index = 2
        while phases.get(f'lap{index}_start') is not None:
            lap_starts.append(float(phases[f'lap{index}_start']))
            index += 1
    elif phases.get('run_start') is not None:
        lap_starts.append(float(phases['run_start']))
        previous_end = float(phases['run_start'])
        seen_first_spin = False
        for entry in phases.get('segments', []):
            segment = entry['segment']
            if segment and segment[0] == 'spin':
                if seen_first_spin:
                    lap_starts.append(previous_end)
                seen_first_spin = True
            previous_end = float(entry['end'])
    if not lap_starts or phases.get('run_end') is None:
        return []
    run_end = float(phases['run_end'])
    bounds = lap_starts + [run_end]
    return [(bounds[i], bounds[i + 1]) for i in range(len(bounds) - 1)]


def t2_stops_segments(phases):
    """phases.json から (停止点, 周回区間) を作る。"""
    stops = []
    for entry in phases.get('segments', []):
        segment = entry['segment']
        if not segment:
            continue
        end = float(entry['end'])
        if segment[0] == 'goto':
            stops.append(dict(t=end, goal=(float(segment[1]),
                                           float(segment[2]), None),
                              condition=None))
        elif segment[0] == 'align':
            stops.append(dict(t=end, goal=(0.0, 0.0, float(segment[1])),
                              condition=None))
    stops.sort(key=lambda stop: stop['t'])
    return stops, lap_intervals(phases)


def map_pose_rows(path):
    """map_pose.csv の最適化後姿勢を推定系列の列へ変換する。"""
    rows = []
    with open(path, encoding='utf-8', newline='') as f:
        reader = csv.reader(f)
        header = next(reader)
        if header[:5] != ['sec', 'nanosec', 'opt_x', 'opt_y', 'opt_yaw']:
            raise ValueError(f'{path}: 未対応のヘッダ {header}')
        for row in reader:
            if len(row) < 5:
                continue
            rows.append(row[:5])
    return rows


def cmd_t1(args):
    payload = json.loads(Path(args.arrival_result).read_text(encoding='utf-8'))
    last_stamp, truth_rows = load_arrival_truth(args.arrival_truth)
    stops, skipped = t1_stops(payload, last_stamp)
    out_dir = Path(args.out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    write_stops_csv(out_dir / 'stops.csv', stops)
    write_series_csv(out_dir / 'truth.csv', truth_rows)
    print(f't1: 停止点 {len(stops)} 件（対象外: 制約確認 '
          f'{skipped["constraint"]} 件、測定無効 {skipped["invalid"]} 件、'
          f'時刻なし {skipped["no_timing"]} 件）、真値 {len(truth_rows)} 行')
    print(f't1: {out_dir}/stops.csv, {out_dir}/truth.csv を書きました')
    return 0


def cmd_t2(args):
    phases = json.loads(Path(args.phases).read_text(encoding='utf-8'))
    stops, segments = t2_stops_segments(phases)
    out_dir = Path(args.out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    write_stops_csv(out_dir / 'stops.csv', stops)
    write_segments_csv(out_dir / 'segments.csv', segments)
    print(f't2: 停止点 {len(stops)} 件、周回区間 {len(segments)} 件')
    print(f't2: {out_dir}/stops.csv, {out_dir}/segments.csv を書きました')
    return 0


def cmd_map_pose(args):
    rows = map_pose_rows(args.map_pose)
    write_series_csv(args.out, rows)
    print(f'map-pose: 推定系列 {len(rows)} 行を {args.out} へ書きました')
    return 0


def parse_args(argv=None):
    parser = argparse.ArgumentParser(
        description='T1／T2 シナリオ雛形の記録から屋内測位基準の集計入力を作る')
    sub = parser.add_subparsers(dest='command', required=True)

    p_t1 = sub.add_parser('t1', help='到達検証の記録から停止点と真値を作る')
    p_t1.add_argument('--arrival-result', required=True,
                      help='verify_arrival の結果 JSON')
    p_t1.add_argument('--arrival-truth', required=True,
                      help='真値サイドカー CSV（trial 列付き）')
    p_t1.add_argument('--out-dir', required=True, help='出力ディレクトリ')
    p_t1.set_defaults(func=cmd_t1)

    p_t2 = sub.add_parser('t2', help='地図化走行の phases.json から停止点と区間を作る')
    p_t2.add_argument('--phases', required=True, help='drive_mapping の phases.json')
    p_t2.add_argument('--out-dir', required=True, help='出力ディレクトリ')
    p_t2.set_defaults(func=cmd_t2)

    p_mp = sub.add_parser('map-pose', help='map_pose.csv から推定系列を作る')
    p_mp.add_argument('--map-pose', required=True, help='record_map_pose.py の CSV')
    p_mp.add_argument('--out', required=True, help='出力する推定 CSV')
    p_mp.set_defaults(func=cmd_map_pose)
    return parser.parse_args(argv)


def main(argv=None):
    args = parse_args(argv)
    try:
        return args.func(args)
    except (OSError, ValueError, KeyError) as error:
        print(f'エラー: {error}', file=sys.stderr)
        return 1


if __name__ == '__main__':
    sys.exit(main())
