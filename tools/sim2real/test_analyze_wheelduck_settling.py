"""analyze_wheelduck_settling の単体テスト（合成データ）。

関節時系列は 50 Hz で合成する。指令は leg ごとに直線補間で遷移し、
その後一定（plateau）に保たれる、実ドライバの指令の出方に合わせた形。
"""
import math
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).parent))
import analyze_wheelduck_settling as aws  # noqa: E402

DT = 0.02
BASE = {j: 0.0 for j in aws.JOINTS}


def build_rows(legs):
    """legs = [(target dict, hold_sec, err_fn)] から rows を合成する。

    err_fn(t_hold, joint) は保持区間の関節別誤差（実測 − 目標）を返す。
    先頭に 1 秒の初期 plateau（開始姿勢）を置く。
    """
    rows = []
    t = 0.0

    def push(cmd, state):
        nonlocal t
        rows.append({'t': t, 'cmd': dict(cmd), 'state': dict(state)})
        t += DT

    cur = dict(BASE)
    for _ in range(int(1.0 / DT)):
        push(cur, cur)
    for target, hold_sec, err_fn in legs:
        start = dict(cur)
        steps = int(1.0 / DT)
        for i in range(1, steps + 1):
            frac = i / steps
            cmd = {j: start[j] + (target[j] - start[j]) * frac
                   for j in aws.JOINTS}
            push(cmd, cmd)
        cur = dict(target)
        for i in range(int(hold_sec / DT)):
            th = i * DT
            state = {j: cur[j] + err_fn(th, j) for j in aws.JOINTS}
            push(cur, state)
    return rows


def tgt(**kw):
    d = dict(BASE)
    d.update(kw)
    return d


def test_settling_leg():
    # shoulder_lift の誤差が指数減衰して静定する leg
    rows = build_rows([
        (tgt(shoulder_lift=0.5), 6.0,
         lambda th, j: 0.03 * math.exp(-th / 1.5) if j == 'shoulder_lift' else 0.0),
    ])
    result = aws.analyze(rows)
    assert len(result['legs']) == 1
    leg = result['legs'][0]
    assert leg['dominant_joint'] == 'shoulder_lift'
    assert leg['settled_within_sec'] is not None
    assert 1.0 < leg['settled_within_sec'] < 3.5
    assert leg['shape'] == 'settled'
    assert leg['final_err_rad'] < aws.SETTLE_ERR_RAD


def test_steady_offset_leg():
    # 保持荷重下の lift を模した定常ずれ（shoulder_lift に +0.025 rad）
    rows = build_rows([
        (tgt(shoulder_lift=0.5, elbow_flex=-0.8), 10.0,
         lambda th, j: 0.025 if j == 'shoulder_lift' else 0.002),
    ])
    leg = aws.analyze(rows)['legs'][0]
    assert leg['settled_within_sec'] is None
    assert leg['shape'] == 'steady'
    assert leg['dominant_joint'] == 'shoulder_lift'
    assert leg['final_err_rad'] == pytest.approx(0.025, abs=1e-3)
    assert leg['dominance_share']['shoulder_lift'] > 0.99


def test_oscillating_leg():
    rows = build_rows([
        (tgt(elbow_flex=-0.6), 10.0,
         lambda th, j: (0.02 + 0.004 * math.sin(2 * math.pi * 2 * th))
         if j == 'elbow_flex' else 0.0),
    ])
    leg = aws.analyze(rows)['legs'][0]
    assert leg['settled_within_sec'] is None
    assert leg['shape'] == 'oscillating'
    assert leg['dominant_joint'] == 'elbow_flex'


def test_decaying_leg():
    # 30 秒粘っても閾値に届かない減衰途上（0.030 → 0.014 rad）
    rows = build_rows([
        (tgt(wrist_flex=0.3), 20.0,
         lambda th, j: (0.030 - 0.016 * th / 20.0) if j == 'wrist_flex' else 0.0),
    ])
    leg = aws.analyze(rows)['legs'][0]
    assert leg['settled_within_sec'] is None
    assert leg['shape'] == 'decaying'
    assert leg['drift_rad'] < -aws._DRIFT_RAD


def test_segmentation_and_reaim_merge():
    # 2 leg + 2 本目保持中の小さな寄せ直し（0.01 rad）は 1 leg に束ねる
    rows = build_rows([
        (tgt(shoulder_pan=0.4), 3.0, lambda th, j: 0.0),
        (tgt(shoulder_pan=-0.2, elbow_flex=-0.5), 3.0, lambda th, j: 0.0),
    ])
    # 2 本目の保持区間の途中で elbow_flex の指令を +0.01 ずらす（寄せ直し）
    half = len(rows) - int(1.5 / DT)
    for r in rows[half:]:
        r['cmd']['elbow_flex'] += 0.01
        r['state']['elbow_flex'] += 0.01
    result = aws.analyze(rows)
    assert result['segments_total'] == 3  # 初期 + leg 2 本（寄せ直しは束ねた）
    assert len(result['legs']) == 2
    assert result['legs'][1]['target']['elbow_flex'] == pytest.approx(-0.49)


def test_csv_roundtrip(tmp_path):
    rows = build_rows([
        (tgt(shoulder_lift=0.5), 3.0,
         lambda th, j: 0.02 if j == 'shoulder_lift' else 0.0),
    ])
    path = tmp_path / 'joints.csv'
    with open(path, 'w', newline='') as f:
        f.write(','.join(aws.csv_header()) + '\n')
        for r in rows:
            vals = [f"{r['t']:.4f}"]
            vals += [f"{r['cmd'][j]:.6f}" for j in aws.JOINTS]
            vals += [f"{r['state'][j]:.6f}" for j in aws.JOINTS]
            f.write(','.join(vals) + '\n')
    loaded = aws.load_joint_rows(path)
    assert len(loaded) == len(rows)
    leg = aws.analyze(loaded)['legs'][0]
    assert leg['dominant_joint'] == 'shoulder_lift'
    assert leg['final_err_rad'] == pytest.approx(0.02, abs=1e-3)


def test_load_rejects_missing_columns(tmp_path):
    path = tmp_path / 'bad.csv'
    path.write_text('t,cmd_shoulder_pan\n0.0,0.0\n')
    with pytest.raises(ValueError):
        aws.load_joint_rows(path)


def test_pick_results_matching():
    rows = build_rows([
        (tgt(shoulder_lift=0.5), 5.0,
         lambda th, j: 0.025 if j == 'shoulder_lift' else 0.0),
    ])
    pick = {'legs': [{'leg': 'lift', 'settled': False,
                      'final_joint_err_rad': 0.0235}]}
    leg = aws.analyze(rows, pick)['legs'][0]
    assert leg['recorded_leg'] == 'lift'
    assert leg['recorded_settled'] is False
    assert leg['final_err_delta_rad'] == pytest.approx(0.025 - 0.0235, abs=1e-3)
