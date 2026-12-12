"""記録（steps.csv、samples.csv、run.json）から指標と合否を計算して、metrics.csv と verdict.json、summary.txt を書く。

  ros2 run so101_eval analyze /eval/so101_step_<日時> [基準名=値 ...]    例: coverage_max_gap_s=0.2
ノード（eval_step_response）も最後にこれを呼ぶ。記録だけ残っていれば、あとから基準を変えて計算し直せる。

結果は PASS / FAIL / INVALID。終了コードは PASS が 0、FAIL が 1、INVALID が 4。
INVALID は、データが足りない（カバー率）行がすべて「ノード自身が止まったステップ」で起き、ほかに FAIL がないとき
（box の一時停止など。アームの FAIL ではないので、やり直す）。PASS にはならない。

合格にするには、次のすべてが必要:
  - run.json の expected_steps どおり、全ステップ × 6 関節の行が steps.csv にある（途中で終わった記録は FAIL。run.json がない記録も FAIL）
  - どの関節・ステップにも十分なサンプルがある（metrics.check_coverage。足りなければ FAIL）
  - 各行が、そのステップの profile の基準を満たす
"""
import csv
import json
import math
import os
import sys

from so101_eval import metrics
from so101_joint_commander import joints

STEP_FIELDS = ['step', 'name', 'profile', 't_cmd', 't_end', 'joint', 'start', 'target', 'sent', 'raw', 'tick_max_s']
SAMPLE_FIELDS = ['t', 'stamp', 'joint', 'position', 'velocity']
METRIC_FIELDS = ['step', 'name', 'profile', 'joint', 'start_deg', 'target_deg', 'step_deg', 'samples',
                 'steady_error_deg', 'steady_error_max_deg', 'amplitude_deg', 'settling_time_s', 'overshoot_pct',
                 'min_deg', 'max_deg', 'recv_gap_max_s', 'tick_max_s', 'stalled', 'judged', 'pass', 'reasons']
WORST_ITEMS = (('error', 'steady_error_max_deg'), ('amplitude', 'amplitude_deg'),
               ('settling', 'settling_time_s'), ('overshoot', 'overshoot_pct'))


def read_csv(path):
    with open(path, newline='') as f:
        return list(csv.DictReader(f))


def read_run_info(run_dir):
    path = os.path.join(run_dir, 'run.json')
    if not os.path.exists(path):
        return {}
    with open(path) as f:
        return json.load(f)


def _float_or_none(v):
    try:
        return float(v) if v not in (None, '') else None
    except ValueError:
        return None


def analyze_records(steps, samples, limits=None, criteria=None, expected_steps=None, timer_period_s=None):
    """steps/samples は CSV の行（dict）のリスト。指標の行のリストと、全体の結果 dict を返す。

    timer_period_s: 評価ノードのタイマーの周期（run.json）。ステップの tick_max_s がこれ + stall_margin_s を超えたら、
    そのステップは「ノードが止まった」。分からなければ 0.1 s。
    """
    limits = limits or joints.DEFAULT_LIMITS
    stall_limit = (timer_period_s or 0.1) + dict(metrics.DEFAULT_CRITERIA, **(criteria or {}))['stall_margin_s']
    by_joint = {}
    for s in samples:
        by_joint.setdefault(s['joint'], []).append((float(s['t']), float(s['position'])))
    for v in by_joint.values():
        v.sort()

    problems = []
    inferred = expected_steps is None
    indexes = sorted({int(st['step']) for st in steps})
    if inferred:
        # run.json がないと、記録がどこまであるべきか分からない。途中で終わった記録を PASS にしないため、不完全として扱う
        expected_steps = (indexes[-1] + 1) if indexes else 0
        problems.append('run.json is missing: the expected number of steps is unknown, so the record cannot be shown to be complete')
    seen = {}
    for st in steps:
        seen.setdefault(int(st['step']), []).append(st['joint'])
    for k in range(expected_steps):
        got = seen.get(k, [])
        missing = [j for j in joints.JOINT_NAMES if j not in got]
        if missing or len(got) != len(joints.JOINT_NAMES):
            problems.append(f'step {k}: rows for {len(got)} of {len(joints.JOINT_NAMES)} joints'
                            + (f' (missing: {", ".join(missing)})' if missing else ''))
    if expected_steps == 0:
        problems.append('no steps recorded')

    rows = []
    gaps_all = []
    for st in steps:
        j = st['joint']
        t0, t1 = float(st['t_cmd']), float(st['t_end'])
        start, target = float(st['start']), float(st['target'])
        profile = st.get('profile') or 'step'
        seg = [(t - t0, p) for t, p in by_joint.get(j, []) if t0 <= t <= t1]
        seg_t = [t for t, _ in seg]
        gaps = [b - a for a, b in zip(seg_t, seg_t[1:])]
        gaps_all.extend(gaps)
        m = metrics.step_metrics([t for t, _ in seg], [p for _, p in seg], start, target, t1 - t0, criteria)
        moving = abs(target - start) > 1e-9
        ok, reasons, judged = metrics.judge(m, limits[j][0], limits[j][1], profile, criteria, moving)
        tick = _float_or_none(st.get('tick_max_s'))
        stalled = tick is not None and tick > stall_limit
        # カバー率が足りず、かつノード自身が止まっていたステップは、アームの FAIL ではなく INVALID（やり直す）
        violated = m.get('observed_error_max_deg', 0.0) > dict(metrics.DEFAULT_CRITERIA, **(criteria or {}))['steady_error_deg']
        invalid = ((not ok) and stalled and not m.get('valid') and not violated
                   and str(m.get('reason', '')).startswith('insufficient coverage'))
        if invalid:
            reasons = reasons + [f'node stalled: timer interval max {tick:.3f} s > {stall_limit:.3f} s']
        row = {'step': st['step'], 'name': st['name'], 'profile': profile, 'joint': j,
               'start_deg': math.degrees(start), 'target_deg': math.degrees(target),
               'recv_gap_max_s': max(gaps) if gaps else '', 'tick_max_s': tick if tick is not None else '',
               'stalled': stalled, 'invalid': invalid,
               'pass': ok, 'reasons': '; '.join(reasons), 'judged': ' '.join(sorted(judged))}
        for k in METRIC_FIELDS:
            if k in m and k not in row:
                row[k] = m[k]
        rows.append(row)

    failed = [r for r in rows if not r['pass']]
    invalid_rows = [r for r in failed if r['invalid']]
    real_failed = [r for r in failed if not r['invalid']]
    worst = {}
    for item, key in WORST_ITEMS:
        vals = [r[key] for r in rows if item in r['judged'].split() and r.get(key) is not None]
        worst[key] = max(vals) if vals else None
    expected_rows = expected_steps * len(joints.JOINT_NAMES)
    complete = not problems and len(rows) == expected_rows
    if not (rows and complete) or real_failed:
        result = 'FAIL'
    elif invalid_rows:
        result = 'INVALID'
    else:
        result = 'PASS'
    recv_max, recv_p99 = metrics.interval_stats(gaps_all)
    ticks = [r['tick_max_s'] for r in rows if r['tick_max_s'] != '']
    summary = {
        'result': result,
        'invalid_reason': 'node stalled' if result == 'INVALID' else None,
        'receive_interval_max_s': recv_max,
        'receive_interval_p99_s': recv_p99,
        'tick_max_s': max(ticks) if ticks else None,
        'tick_stall_limit_s': stall_limit,
        'invalid_steps': sorted({int(r['step']) for r in invalid_rows}),
        'expected_steps': expected_steps,
        'expected_steps_inferred': inferred,
        'expected_joint_steps': expected_rows,
        'evaluated': len(rows),
        'failed': len(failed),
        'criteria': dict(metrics.DEFAULT_CRITERIA, **(criteria or {})),
        'worst': worst,
        'failures': [{'step': r['step'], 'name': r['name'], 'joint': r['joint'], 'reasons': r['reasons'],
                      'invalid': r['invalid']} for r in failed],
        'problems': problems,
    }
    return rows, summary


def _fmt(v):
    if isinstance(v, float):
        return 'inf' if math.isinf(v) else f'{v:.6g}'
    return v


def exit_code(summary):
    return {'PASS': 0, 'INVALID': 4}.get(summary['result'], 1)


def write_outputs(run_dir, rows, summary, run_info=None):
    with open(os.path.join(run_dir, 'metrics.csv'), 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=METRIC_FIELDS, extrasaction='ignore')
        w.writeheader()
        for r in rows:
            w.writerow({k: _fmt(r.get(k, '')) for k in METRIC_FIELDS})
    js = json.loads(json.dumps(summary, default=str).replace('Infinity', '"inf"'))
    with open(os.path.join(run_dir, 'verdict.json'), 'w') as f:
        json.dump(js, f, indent=2, ensure_ascii=False)
    result_text = summary['result'] + (f" ({summary['invalid_reason']}: steps {summary['invalid_steps']}; run again)"
                                       if summary['result'] == 'INVALID' else '')
    lines = [f"result: {result_text}  ({summary['evaluated'] - summary['failed']}/{summary['expected_joint_steps']} joint-steps passed,"
             f" {summary['evaluated']} evaluated, {summary['expected_steps']} steps)",
             'criteria: ' + ', '.join(f'{k}={v}' for k, v in summary['criteria'].items()),
             'worst (judged items only): ' + ', '.join(f'{k}={_fmt(v)}' for k, v in summary['worst'].items() if v is not None)]
    lines.append('receive interval: max={} s, p99={} s; node timer interval max={} s (stall limit {} s)'.format(
        _fmt(summary['receive_interval_max_s']) if summary['receive_interval_max_s'] is not None else 'n/a',
        _fmt(summary['receive_interval_p99_s']) if summary['receive_interval_p99_s'] is not None else 'n/a',
        _fmt(summary['tick_max_s']) if summary['tick_max_s'] is not None else 'n/a', _fmt(summary['tick_stall_limit_s'])))
    host = (run_info or {}).get('host')
    if host:
        lines.append(f"host: {host.get('hostname')} loadavg {host.get('loadavg_start')} -> {host.get('loadavg_end')}")
    for p in summary['problems']:
        lines.append(f'INCOMPLETE {p}')
    for fl in summary['failures']:
        lines.append(f"{'INVALID' if fl.get('invalid') else 'FAIL'} {fl.get('step', '')} {fl.get('name', '')} {fl.get('joint', '')}: {fl['reasons']}")
    with open(os.path.join(run_dir, 'summary.txt'), 'w') as f:
        f.write('\n'.join(lines) + '\n')
    return lines


def parse_cli_criteria(args):
    """['coverage_max_gap_s=0.2', ...] → 検証済みの dict。"""
    out = {}
    for a in args:
        if '=' not in a:
            raise ValueError(f'expected key=value, got {a!r}')
        k, v = a.split('=', 1)
        out[k] = v
    return metrics.parse_overrides(out)


def analyze_dir(run_dir, criteria=None):
    steps = read_csv(os.path.join(run_dir, 'steps.csv'))
    samples = read_csv(os.path.join(run_dir, 'samples.csv'))
    info = read_run_info(run_dir)
    limits = {k: tuple(v) for k, v in info['limits'].items()} if 'limits' in info else None
    # run.json に記録した基準の上書き（評価時の値）に、呼び出しの値を重ねる
    merged = dict(info.get('criteria_overrides') or {}, **(criteria or {}))
    rows, summary = analyze_records(steps, samples, limits=limits, criteria=merged,
                                    expected_steps=info.get('expected_steps'), timer_period_s=info.get('timer_period_s'))
    return write_outputs(run_dir, rows, summary, info), summary


def main(argv=None):
    argv = sys.argv[1:] if argv is None else argv
    argv = [a for a in argv if not a.startswith('--ros-args')]
    if not argv:
        print('usage: analyze <run_dir> [criteria_name=value ...]', file=sys.stderr)
        return 2
    try:
        criteria = parse_cli_criteria(argv[1:])
    except ValueError as e:
        print(f'analyze: {e}', file=sys.stderr)
        return 2
    lines, summary = analyze_dir(argv[0], criteria)
    print('\n'.join(lines))
    return exit_code(summary)


if __name__ == '__main__':
    sys.exit(main())
