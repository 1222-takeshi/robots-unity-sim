#!/usr/bin/env python3
"""WheelDuck サイクル試行の関節静定を、関節時系列 CSV から読み解く解析ツール。

保持・運搬中のドライバ中断＝静定判定未達）の切り分け用。
従来の試行記録（pick_results.json）は leg ごとの最終関節誤差（全関節の最大値）
しか残らず、「どの関節が」「どういう時間経過で」静定しないかを読めなかった。
本ツールは record_wheelduck_joints.py で記録した /joint_commands と
/joint_states の時系列から、leg ごとに次を再構成する。

- 指令の plateau（一定区間）を leg の目標として切り出し、保持区間の
  関節別誤差 e_j(t) = 実測 − 目標 を出す
- 最終誤差（保持区間末尾 0.4 秒の平均）と支配関節（最も誤差の大きい関節）
- 静定までの時間（ドライバの既存の静定判定＝誤差 0.012 rad が 0.4 秒継続、
  を読みの定義としてそのまま使う）
- 誤差の形の分類（steady=定常ずれ / oscillating=振動 / decaying=減衰途上 /
  growing=増大）。分類は読みの補助であり、合否判定ではない

読み値の定義はドライバ（wheelduck_cycle_driver.py の move_to）の既存値を
そのまま使っており、新しい判定基準は作らない。ドライバ本体の挙動は変えない
（本ツールは記録の読み取り専用）。
"""
import argparse
import csv
import json
import math
import sys
from pathlib import Path

JOINTS = ['shoulder_pan', 'shoulder_lift', 'elbow_flex',
          'wrist_flex', 'wrist_roll', 'gripper']
ARM = JOINTS[:5]

# ドライバ move_to の既存の静定判定（読みの定義として流用。変更しない）
SETTLE_ERR_RAD = 0.012
SETTLE_HOLD_SEC = 0.4

# plateau 切り出しのパラメータ（記録の読み方の都合であり、判定値ではない）
_CMD_EPS = 1e-6          # 指令が一定とみなすサンプル間変化の上限 [rad]
_PLATEAU_MIN_SEC = 0.3   # leg 目標とみなす plateau の最小継続時間 [s]
_REAIM_MERGE_RAD = 0.02  # これ以下の目標差は同一 leg 内の寄せ直しとして束ねる [rad]

# 形の分類の目安（記述用の目安であり、合否の物差しではない）
_OSC_STD_RAD = 0.0015
_DRIFT_RAD = 0.002


def csv_header():
    return (['t'] + [f'cmd_{j}' for j in JOINTS]
            + [f'state_{j}' for j in JOINTS])


def load_joint_rows(path):
    """関節時系列 CSV を読み、[{t, cmd:{j:v}, state:{j:v}}] を返す。"""
    rows = []
    with open(path, newline='') as f:
        reader = csv.DictReader(f)
        missing = [c for c in csv_header() if c not in (reader.fieldnames or [])]
        if missing:
            raise ValueError(f'列が不足しています: {missing}')
        for rec in reader:
            rows.append({
                't': float(rec['t']),
                'cmd': {j: float(rec[f'cmd_{j}']) for j in JOINTS},
                'state': {j: float(rec[f'state_{j}']) for j in JOINTS},
            })
    rows.sort(key=lambda r: r['t'])
    return rows


def _plateaus(rows):
    """指令（ARM 関節）が一定の区間を [{t0, t1, target}] で返す。

    target は区間内の最終サンプルの指令値。区間の継続時間はサンプル時刻差で測る。
    """
    plats = []
    start = 0
    for i in range(1, len(rows) + 1):
        if i < len(rows):
            d = max(abs(rows[i]['cmd'][j] - rows[i - 1]['cmd'][j]) for j in ARM)
            if d <= _CMD_EPS:
                continue
        # i-1 までが plateau
        if i - 1 >= start:
            t0, t1 = rows[start]['t'], rows[i - 1]['t']
            if t1 - t0 >= _PLATEAU_MIN_SEC:
                plats.append({'t0': t0, 't1': t1,
                              'target': dict(rows[i - 1]['cmd'])})
        start = i
    return plats


def segment_legs(rows):
    """plateau 列を leg 区間に束ねる。

    目標差が _REAIM_MERGE_RAD 以下の plateau は同一 leg 内の寄せ直し
    （close 中の IK 寄せ直し等）として前の区間に束ね、目標は最後の plateau
    のものに更新する。各区間は {target, t0, t1, has_ramp_in} を持つ。
    t0/t1 は保持区間（plateau の和集合）の最初と最後で、区間内の誤差は
    この範囲のサンプルで評価する。
    """
    segs = []
    for p in _plateaus(rows):
        if segs:
            prev = segs[-1]
            diff = max(abs(p['target'][j] - prev['target'][j]) for j in ARM)
            if diff <= _REAIM_MERGE_RAD:
                prev['t1'] = p['t1']
                prev['target'] = p['target']
                continue
        segs.append({'target': p['target'], 't0': p['t0'], 't1': p['t1'],
                     'has_ramp_in': len(segs) > 0})
    return segs


def _mean(v):
    return sum(v) / len(v) if v else 0.0


def _std(v):
    if len(v) < 2:
        return 0.0
    m = _mean(v)
    return math.sqrt(sum((x - m) ** 2 for x in v) / (len(v) - 1))


def analyze_segment(rows, seg):
    """1 leg 区間の保持区間について関節別誤差と形を集計する。"""
    win = [r for r in rows if seg['t0'] - 1e-9 <= r['t'] <= seg['t1'] + 1e-9]
    tgt = seg['target']
    ts = [r['t'] for r in win]
    err = {j: [r['state'][j] - tgt[j] for r in win] for j in ARM}
    emax = [max(abs(err[j][i]) for j in ARM) for i in range(len(win))]

    # 静定までの時間（既存の判定の読み方：E(t) < 0.012 が 0.4 秒継続）
    settled_within = None
    run_start = None
    for i, t in enumerate(ts):
        if emax[i] < SETTLE_ERR_RAD:
            if run_start is None:
                run_start = t
            elif t - run_start >= SETTLE_HOLD_SEC:
                settled_within = run_start - seg['t0']
                break
        else:
            run_start = None

    # 最終誤差（末尾 0.4 秒の平均。ドライバの最終値は瞬時値のため近似である）
    tail = [i for i, t in enumerate(ts) if t >= ts[-1] - SETTLE_HOLD_SEC] or [len(ts) - 1]
    final_by_joint = {j: _mean([err[j][i] for i in tail]) for j in ARM}
    dominant = max(ARM, key=lambda j: abs(final_by_joint[j]))
    final_err = abs(final_by_joint[dominant])

    # 支配関節の時間占有率
    share = {j: 0 for j in ARM}
    for i in range(len(win)):
        share[max(ARM, key=lambda j: abs(err[j][i]))] += 1
    share = {j: (c / len(win) if win else 0.0) for j, c in share.items()}

    # 形の分類（保持区間の頭と尾の比較。短い区間では割合で切る）
    dur = ts[-1] - ts[0] if len(ts) > 1 else 0.0
    w = min(2.0, 0.4 * dur)
    head = [e for t, e in zip(ts, emax) if t <= ts[0] + w]
    tail_e = [e for t, e in zip(ts, emax) if t >= ts[-1] - w]
    drift = _mean(tail_e) - _mean(head)
    osc_std = _std([e - _mean(tail_e) for e in tail_e])
    if settled_within is not None:
        shape = 'settled'
    elif osc_std > _OSC_STD_RAD:
        shape = 'oscillating'
    elif drift < -_DRIFT_RAD:
        shape = 'decaying'
    elif drift > _DRIFT_RAD:
        shape = 'growing'
    else:
        shape = 'steady'
    return {
        't0': seg['t0'], 't1': seg['t1'], 'duration_sec': dur,
        'samples': len(win),
        'target': {j: tgt[j] for j in ARM},
        'settled_within_sec': settled_within,
        'final_err_rad': final_err,
        'final_by_joint_rad': final_by_joint,
        'dominant_joint': dominant,
        'dominance_share': share,
        'shape': shape,
        'drift_rad': drift,
        'tail_osc_std_rad': osc_std,
        'tail_mean_err_rad': _mean(tail_e),
    }


def analyze(rows, pick_results=None):
    segs = segment_legs(rows)
    legs = [analyze_segment(rows, s) for s in segs if s['has_ramp_in']]
    result = {'segments_total': len(segs), 'legs': legs}
    if pick_results is not None:
        rec_legs = pick_results.get('legs', [])
        result['pick_results_legs'] = len(rec_legs)
        for leg, rec in zip(legs, rec_legs):
            leg['recorded_leg'] = rec.get('leg')
            leg['recorded_settled'] = rec.get('settled')
            leg['recorded_final_joint_err_rad'] = rec.get('final_joint_err_rad')
            if rec.get('final_joint_err_rad') is not None:
                leg['final_err_delta_rad'] = (
                    leg['final_err_rad'] - rec['final_joint_err_rad'])
    return result


def render_summary(result, source):
    lines = [f'== 関節静定の再構成: {source} ==',
             f"leg 区間: {result['legs'].__len__()} 件"
             f"（plateau 区間 {result['segments_total']} 件）",
             '読み方: 静定 = 誤差 0.012 rad が 0.4 秒継続（ドライバの既存値）。'
             '形の分類は読みの補助で合否ではない。']
    for i, leg in enumerate(result['legs']):
        name = leg.get('recorded_leg') or f'leg_{i}'
        sw = leg['settled_within_sec']
        sw_s = f'{sw:.2f} 秒で静定' if sw is not None else '静定せず'
        lines.append(
            f"- {name}: 最終誤差={leg['final_err_rad']:.4f} rad "
            f"支配関節={leg['dominant_joint']}"
            f"（占有率 {leg['dominance_share'][leg['dominant_joint']]:.0%}）、"
            f"{sw_s}、形={leg['shape']}、"
            f"尾平均={leg['tail_mean_err_rad']:.4f} rad、"
            f"drift={leg['drift_rad']:+.4f} rad、"
            f"尾振動 std={leg['tail_osc_std_rad']:.4f} rad")
        per = '、'.join(f"{j}={leg['final_by_joint_rad'][j]:+.4f}" for j in ARM)
        lines.append(f'    関節別最終誤差: {per}')
        if 'recorded_final_joint_err_rad' in leg:
            lines.append(
                f"    記録との対応: pick_results の {leg['recorded_leg']} "
                f"settled={leg['recorded_settled']}、"
                f"最終関節誤差={leg['recorded_final_joint_err_rad']}、"
                f"差={leg.get('final_err_delta_rad')}")
    return '\n'.join(lines)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('joints_csv', help='record_wheelduck_joints.py の出力 CSV')
    ap.add_argument('--pick-results', help='対応づける pick_results.json（任意）')
    ap.add_argument('--json', action='store_true', help='JSON で出す')
    args = ap.parse_args(argv)
    rows = load_joint_rows(args.joints_csv)
    pick = None
    if args.pick_results:
        pick = json.loads(Path(args.pick_results).read_text())
    result = analyze(rows, pick)
    result['source'] = str(args.joints_csv)
    if args.json:
        print(json.dumps(result, indent=2, ensure_ascii=False))
    else:
        print(render_summary(result, args.joints_csv))
    return 0


if __name__ == '__main__':
    sys.exit(main())
