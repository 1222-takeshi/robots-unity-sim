import csv
import json
import math
import os

import pytest

from so101_eval import analyze
from so101_joint_commander import joints

J = joints.JOINT_NAMES


def write_run(run_dir, tau, profile='step', n_steps=2, drop_steps_after=None, drop_joint=None,
              cut_after=None, only_two_samples=False, overrun_deg=0.0, expected_steps=None, hold_s=3.0,
              tick_max=None, gap_after=None, gap_s=0.0, run_extra=None):
    """関節ごとに 1 次遅れで目標に追従する記録を作る。"""
    steps, samples = [], []
    prev = {n: 0.0 for n in J}
    seq = [{n: 0.0 for n in J}]
    for k in range(1, n_steps):
        seq.append({n: 0.5 * joints.DEFAULT_LIMITS[n][1] for n in J})
    seq[-1]['gripper'] = joints.DEFAULT_LIMITS['gripper'][1]
    t0 = 0.0
    for k, target in enumerate(seq):
        t1 = t0 + hold_s
        for n in J:
            if drop_joint == n and k == len(seq) - 1:
                continue
            if drop_steps_after is not None and k >= drop_steps_after:
                continue
            steps.append({'step': k, 'name': f's{k}', 'profile': profile, 't_cmd': t0, 't_end': t1, 'joint': n,
                          'start': prev[n], 'target': target[n], 'sent': target[n], 'raw': False,
                          'tick_max_s': '' if tick_max is None else tick_max.get(k, 0.1)})
        t = t0
        while t <= t1 + 1e-9:
            if cut_after is not None and k == len(seq) - 1 and t - t0 > cut_after:
                break
            if gap_after is not None and k == len(seq) - 1 and gap_after <= t - t0 < gap_after + gap_s:
                t += 0.02
                continue
            for n in J:
                y = target[n] + (prev[n] - target[n]) * math.exp(-(t - t0) / tau)
                if n == 'gripper' and k == len(seq) - 1:
                    y += math.radians(overrun_deg)
                samples.append({'t': t, 'stamp': t, 'joint': n, 'position': y, 'velocity': 0.0})
            t += 0.02
        prev = dict(target)
        t0 = t1
    if only_two_samples:
        samples = [s for s in samples if abs(s['t'] - 0.0) < 1e-9 or abs(s['t'] - hold_s) < 1e-3][:12]
    with open(os.path.join(run_dir, 'steps.csv'), 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=analyze.STEP_FIELDS)
        w.writeheader()
        w.writerows(steps)
    with open(os.path.join(run_dir, 'samples.csv'), 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=analyze.SAMPLE_FIELDS)
        w.writeheader()
        w.writerows(samples)
    with open(os.path.join(run_dir, 'run.json'), 'w') as f:
        info = {'expected_steps': expected_steps if expected_steps is not None else n_steps,
                'limits': joints.DEFAULT_LIMITS, 'timer_period_s': 0.1}
        info.update(run_extra or {})
        json.dump(info, f)


def test_analyze_pass(tmp_path):
    write_run(str(tmp_path), tau=0.1)
    lines, summary = analyze.analyze_dir(str(tmp_path))
    assert summary['result'] == 'PASS', lines
    assert summary['evaluated'] == 12 and summary['expected_joint_steps'] == 12
    for name in ('metrics.csv', 'verdict.json', 'summary.txt'):
        assert (tmp_path / name).exists()
    v = json.loads((tmp_path / 'verdict.json').read_text())
    assert v['result'] == 'PASS' and v['expected_steps'] == 2 and v['expected_steps_inferred'] is False


def test_worst_lists_only_judged_items(tmp_path):
    write_run(str(tmp_path), tau=0.1, profile='pose')
    _, summary = analyze.analyze_dir(str(tmp_path))
    assert summary['result'] == 'PASS'
    assert summary['worst']['settling_time_s'] is None and summary['worst']['overshoot_pct'] is None
    assert 'inf' not in (tmp_path / 'summary.txt').read_text()


def test_analyze_fail_slow(tmp_path):
    write_run(str(tmp_path), tau=1.0)
    _, summary = analyze.analyze_dir(str(tmp_path))
    assert summary['result'] == 'FAIL'
    assert 'settling' in (tmp_path / 'summary.txt').read_text()
    v = json.loads((tmp_path / 'verdict.json').read_text())
    assert v['worst']['settling_time_s'] == 'inf'


def test_analyze_fail_limit(tmp_path):
    write_run(str(tmp_path), tau=0.1, overrun_deg=0.5, profile='limits')
    _, summary = analyze.analyze_dir(str(tmp_path))
    assert summary['result'] == 'FAIL'
    assert [f['joint'] for f in summary['failures']] == ['gripper']
    assert 'outside limits' in (tmp_path / 'summary.txt').read_text()


def test_empty_steps_fails(tmp_path):
    write_run(str(tmp_path), tau=0.1, drop_steps_after=0)
    _, summary = analyze.analyze_dir(str(tmp_path))
    assert summary['result'] == 'FAIL'
    assert any('rows for 0 of 6' in p for p in summary['problems'])


def test_truncated_sequence_fails(tmp_path):
    # 3 ステップのはずが 2 ステップぶんしか記録がない
    write_run(str(tmp_path), tau=0.1, n_steps=2, expected_steps=3)
    _, summary = analyze.analyze_dir(str(tmp_path))
    assert summary['result'] == 'FAIL' and summary['expected_steps'] == 3
    assert any(p.startswith('step 2') for p in summary['problems'])


def test_missing_joint_row_fails(tmp_path):
    write_run(str(tmp_path), tau=0.1, drop_joint='gripper')
    _, summary = analyze.analyze_dir(str(tmp_path))
    assert summary['result'] == 'FAIL'
    assert any('missing: gripper' in p for p in summary['problems'])


def test_data_cut_midway_fails(tmp_path):
    write_run(str(tmp_path), tau=0.1, cut_after=2.1)
    _, summary = analyze.analyze_dir(str(tmp_path))
    assert summary['result'] == 'FAIL'
    assert 'insufficient coverage' in (tmp_path / 'summary.txt').read_text()


def test_two_samples_only_fails(tmp_path):
    write_run(str(tmp_path), tau=0.1, only_two_samples=True)
    _, summary = analyze.analyze_dir(str(tmp_path))
    assert summary['result'] == 'FAIL'


def test_missing_run_json_is_incomplete_even_if_every_row_passes(tmp_path):
    write_run(str(tmp_path), tau=0.1)
    os.remove(tmp_path / 'run.json')
    lines, summary = analyze.analyze_dir(str(tmp_path))
    assert summary['expected_steps_inferred'] is True and summary['failed'] == 0
    assert summary['result'] == 'FAIL'
    assert any('run.json is missing' in p for p in summary['problems'])
    assert any(l.startswith('INCOMPLETE run.json is missing') for l in lines)
    assert analyze.main([str(tmp_path)]) == 1


def test_missing_run_json_partial_record_fails(tmp_path):
    # 3 ステップのうち 2 つだけ記録があり、run.json もない（ステップ単位で途中までの記録）
    write_run(str(tmp_path), tau=0.1, n_steps=2, expected_steps=3)
    os.remove(tmp_path / 'run.json')
    _, summary = analyze.analyze_dir(str(tmp_path))
    assert summary['result'] == 'FAIL'


def test_duplicate_step_rows_fail(tmp_path):
    write_run(str(tmp_path), tau=0.1)
    rows = analyze.read_csv(str(tmp_path / 'steps.csv'))
    with open(tmp_path / 'steps.csv', 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=analyze.STEP_FIELDS)
        w.writeheader()
        w.writerows(rows + [r for r in rows if r['step'] == '1'])   # ステップ 1 の行が 2 組
    _, summary = analyze.analyze_dir(str(tmp_path))
    assert summary['result'] == 'FAIL'
    assert any('step 1: rows for 12 of 6' in p for p in summary['problems'])


def test_duplicate_row_for_one_joint_fails(tmp_path):
    write_run(str(tmp_path), tau=0.1)
    rows = analyze.read_csv(str(tmp_path / 'steps.csv'))
    with open(tmp_path / 'steps.csv', 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=analyze.STEP_FIELDS)
        w.writeheader()
        w.writerows(rows + [rows[0]])   # 1 関節の行だけ重複
    _, summary = analyze.analyze_dir(str(tmp_path))
    assert summary['result'] == 'FAIL' and summary['problems']


def test_cli_exit_codes(tmp_path):
    write_run(str(tmp_path), tau=0.1)
    assert analyze.main([str(tmp_path)]) == 0
    assert analyze.main([]) == 2
    write_run(str(tmp_path), tau=0.1, cut_after=2.1)
    assert analyze.main([str(tmp_path)]) == 1


# --- ノード自身が止まったときの INVALID ---------------------------------------------------

def test_stalled_node_with_missing_samples_is_invalid_not_pass_or_fail(tmp_path):
    # 最後のステップで 0.5 s ぶんサンプルが途切れ、ノードのタイマー間隔も 0.6 s（周期 0.1 s + 余裕 0.1 s を超える）
    write_run(str(tmp_path), tau=0.1, gap_after=1.0, gap_s=0.5, tick_max={0: 0.11, 1: 0.6})
    lines, summary = analyze.analyze_dir(str(tmp_path))
    assert summary['result'] == 'INVALID' and summary['invalid_reason'] == 'node stalled'
    assert summary['invalid_steps'] == [1]
    assert analyze.exit_code(summary) == 4 and analyze.main([str(tmp_path)]) == 4
    text = (tmp_path / 'summary.txt').read_text()
    assert 'result: INVALID (node stalled' in text and 'INVALID 1 s1' in text
    v = json.loads((tmp_path / 'verdict.json').read_text())
    assert v['result'] == 'INVALID' and v['tick_max_s'] == pytest.approx(0.6)


def test_same_gap_without_a_node_stall_is_an_arm_fail(tmp_path):
    # 送信側（アーム）の途切れ。ノードのタイマーは止まっていない → FAIL（再実行しても同じ）
    write_run(str(tmp_path), tau=0.1, gap_after=1.0, gap_s=0.5, tick_max={0: 0.11, 1: 0.12})
    _, summary = analyze.analyze_dir(str(tmp_path))
    assert summary['result'] == 'FAIL' and summary['invalid_steps'] == []
    assert analyze.main([str(tmp_path)]) == 1


def test_observed_error_violation_is_fail_even_when_node_stalled(tmp_path):
    # 受信の欠落とタイマー停止が重なっても、すでに見えている約 28.65° の誤差は FAIL にする（INVALID に隠さない）
    write_run(str(tmp_path), tau=0.1, gap_after=1.0, gap_s=0.5, tick_max={0: 0.11, 1: 0.6}, overrun_deg=28.65)
    lines, summary = analyze.analyze_dir(str(tmp_path))
    assert summary['result'] == 'FAIL'
    rows = analyze.read_csv(str(tmp_path / 'metrics.csv'))
    grip = [r for r in rows if r['joint'] == 'gripper' and r['step'] == '1'][0]
    assert 'observed error' in grip['reasons']   # 違反が見えた行には理由が残る
    assert analyze.main([str(tmp_path)]) == 1


def test_gap_without_tick_data_is_fail(tmp_path):
    write_run(str(tmp_path), tau=0.1, gap_after=1.0, gap_s=0.5)   # tick_max_s の列が空（古い形式）
    _, summary = analyze.analyze_dir(str(tmp_path))
    assert summary['result'] == 'FAIL'


def test_stall_never_hides_a_real_failure(tmp_path):
    # 止まったステップがあっても、別のステップに本物の FAIL（遅い応答）があれば FAIL
    write_run(str(tmp_path), tau=1.0, tick_max={0: 0.6, 1: 0.6}, n_steps=2)
    _, summary = analyze.analyze_dir(str(tmp_path))
    assert summary['result'] == 'FAIL'


def test_stalled_step_with_enough_samples_is_judged_normally(tmp_path):
    write_run(str(tmp_path), tau=0.1, tick_max={0: 0.6, 1: 0.6})
    _, summary = analyze.analyze_dir(str(tmp_path))
    assert summary['result'] == 'PASS'


def test_invalid_with_incomplete_record_is_fail(tmp_path):
    write_run(str(tmp_path), tau=0.1, gap_after=1.0, gap_s=0.5, tick_max={0: 0.11, 1: 0.6}, expected_steps=3)
    _, summary = analyze.analyze_dir(str(tmp_path))
    assert summary['result'] == 'FAIL'


def test_receive_interval_stats_in_verdict_and_summary(tmp_path):
    write_run(str(tmp_path), tau=0.1, gap_after=1.0, gap_s=0.2, tick_max={0: 0.11, 1: 0.11})
    _, summary = analyze.analyze_dir(str(tmp_path))
    assert 0.2 < summary['receive_interval_max_s'] < 0.26
    assert 0.02 <= summary['receive_interval_p99_s'] <= summary['receive_interval_max_s']
    assert 'receive interval: max=0.2' in (tmp_path / 'summary.txt').read_text()
    v = json.loads((tmp_path / 'verdict.json').read_text())
    assert v['receive_interval_max_s'] == pytest.approx(summary['receive_interval_max_s'])
    row = analyze.read_csv(str(tmp_path / 'metrics.csv'))[-1]
    assert float(row['recv_gap_max_s']) == pytest.approx(summary['receive_interval_max_s'], abs=1e-5)


def test_host_info_is_reported(tmp_path):
    write_run(str(tmp_path), tau=0.1, run_extra={'host': {'hostname': 'h1', 'loadavg_start': [0.1, 0.2, 0.3], 'loadavg_end': [0.5, 0.2, 0.3]}})
    analyze.analyze_dir(str(tmp_path))
    assert 'host: h1 loadavg' in (tmp_path / 'summary.txt').read_text()


# --- カバー率の基準の上書き -----------------------------------------------------------------

def test_coverage_gap_can_be_relaxed_by_cli_and_defaults_are_unchanged(tmp_path):
    write_run(str(tmp_path), tau=0.1, gap_after=1.0, gap_s=0.12, tick_max={0: 0.11, 1: 0.11})
    assert analyze.main([str(tmp_path)]) == 1                                  # 既定（0.1 s）
    assert analyze.main([str(tmp_path), 'coverage_max_gap_s=0.2']) == 0       # 緩めると通る
    _, summary = analyze.analyze_dir(str(tmp_path))
    assert summary['criteria']['coverage_max_gap_s'] == 0.1                    # 既定は変わらない


def test_run_json_overrides_are_used_by_analyze(tmp_path):
    write_run(str(tmp_path), tau=0.1, gap_after=1.0, gap_s=0.12, tick_max={0: 0.11, 1: 0.11},
              run_extra={'criteria_overrides': {'coverage_max_gap_s': 0.2}})
    _, summary = analyze.analyze_dir(str(tmp_path))
    assert summary['result'] == 'PASS' and summary['criteria']['coverage_max_gap_s'] == 0.2


def test_cli_rejects_bad_criteria(tmp_path):
    write_run(str(tmp_path), tau=0.1)
    assert analyze.main([str(tmp_path), 'steady_error_deg=5']) == 2     # 合否のしきい値は変えられない
    assert analyze.main([str(tmp_path), 'coverage_max_gap_s=0']) == 2
    assert analyze.main([str(tmp_path), 'coverage_max_gap_s']) == 2
