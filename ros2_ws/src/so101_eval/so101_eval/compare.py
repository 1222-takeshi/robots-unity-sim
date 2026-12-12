"""2 つの記録（例: sim と mock、sim と実機）を、同じ基準で判定し直して、関節ごとの指標の差を出す。

  ros2 run so101_eval compare <基準の記録> <比べる記録> [--criteria <YAML>] [--out <出力先>]

  - 入力の記録（steps.csv、samples.csv、run.json）は読むだけで、書き換えない。metrics.csv などは作り直さない。
  - 2 つの記録のシーケンス（ステップ数・名前・関節）が違えば、比べられないのでエラー（終了コード 2）。
  - 各記録が run.json に持つ criteria_overrides は使わない。
  - 基準は、既定（metrics.DEFAULT_CRITERIA）か、--criteria の YAML（config/criteria_hardware.yaml。実機向けに緩めたもの）。
    どちらを使っても、2 つの記録に同じ基準を当てる。YAML で変えてよいのは DEFAULT_CRITERIA のキーだけ。
  - 全体の結果: 両方が PASS なら PASS、どちらかが FAIL なら FAIL、FAIL がなくどちらかが INVALID なら INVALID。
  - 差は「比べる記録 − 基準の記録」。整定時間が片方だけ無限（最後まで整定しない）のときは inf と表示する。
終了コード: PASS 0、FAIL 1、引数・記録の誤り 2、INVALID 4。
"""
import argparse
import json
import math
import os
import sys

import yaml

from so101_eval import analyze, metrics
from so101_joint_commander import joints

COMPARED = (('steady_error_max_deg', 'error [deg]'), ('amplitude_deg', 'amplitude [deg]'),
            ('settling_time_s', 'settling [s]'), ('overshoot_pct', 'overshoot [%]'))


def load_criteria(path):
    """基準の YAML を検証して返す。DEFAULT_CRITERIA にないキー、有限でない・正でない値は ValueError。"""
    with open(path, 'r') as f:
        data = yaml.safe_load(f)
    if not isinstance(data, dict) or not data:
        raise ValueError(f'{path}: criteria must be a non-empty mapping')
    out = {}
    for k, v in data.items():
        if k not in metrics.DEFAULT_CRITERIA:
            raise ValueError(f"{path}: unknown criteria '{k}'")
        v = float(v)
        if not (math.isfinite(v) and v > 0):
            raise ValueError(f"{path}: '{k}' must be finite and > 0, got {v}")
        out[k] = v
    return out


def evaluate(run_dir, criteria):
    """記録を読み、criteria を既定に重ねて判定する（記録の criteria_overrides は使わない）（ファイルは書かない）。(rows, summary) を返す。"""
    for name in ('steps.csv', 'samples.csv'):
        if not os.path.exists(os.path.join(run_dir, name)):
            raise ValueError(f'{run_dir}: {name} not found')
    steps = analyze.read_csv(os.path.join(run_dir, 'steps.csv'))
    samples = analyze.read_csv(os.path.join(run_dir, 'samples.csv'))
    info = analyze.read_run_info(run_dir)
    limits = {k: tuple(v) for k, v in info['limits'].items()} if 'limits' in info else None
    # 記録ごとの criteria_overrides は引き継がない（2 つの記録に同じ基準を当てるため）
    return analyze.analyze_records(steps, samples, limits=limits, criteria=criteria,
                                   expected_steps=info.get('expected_steps'), timer_period_s=info.get('timer_period_s'))


def _num(v):
    try:
        return float(v)
    except (TypeError, ValueError):
        return None


def _diff(a, b):
    if a is None or b is None:
        return None
    if math.isinf(a) and math.isinf(b):
        return 0.0
    return b - a


def compare(rows_a, rows_b):
    """行ごとの差と、関節ごとの要約を返す。シーケンスが違えば ValueError。"""
    key = lambda r: (int(r['step']), r['joint'])
    a, b = {key(r): r for r in rows_a}, {key(r): r for r in rows_b}
    if set(a) != set(b):
        raise ValueError('the two runs have different steps/joints: ' + ', '.join(
            f'step {s} {j}' for s, j in sorted(set(a) ^ set(b))[:6]))
    for k in a:
        if a[k]['name'] != b[k]['name']:
            raise ValueError(f"step {k[0]} is '{a[k]['name']}' in one run and '{b[k]['name']}' in the other")
    diffs = []
    for k in sorted(a):
        d = {'step': k[0], 'name': a[k]['name'], 'joint': k[1], 'ref_pass': bool(a[k]['pass']), 'other_pass': bool(b[k]['pass'])}
        for m, _ in COMPARED:
            x, y = _num(a[k].get(m)), _num(b[k].get(m))
            judged = m_item(m) in a[k]['judged'].split() and m_item(m) in b[k]['judged'].split()
            d[m] = _diff(x, y) if judged else None
        diffs.append(d)
    return diffs


def m_item(metric):
    return {'steady_error_max_deg': 'error', 'amplitude_deg': 'amplitude', 'settling_time_s': 'settling',
            'overshoot_pct': 'overshoot'}[metric]


def summarize(diffs, rows_a, rows_b):
    """関節ごとに、各指標の差の最大（絶対値）と、基準の記録・比べる記録それぞれの最悪値を返す。"""
    out = {}
    for j in joints.JOINT_NAMES:
        entry = {'ref_failed': 0, 'other_failed': 0}
        entry['ref_failed'] = sum(1 for d in diffs if d['joint'] == j and not d['ref_pass'])
        entry['other_failed'] = sum(1 for d in diffs if d['joint'] == j and not d['other_pass'])
        for m, _ in COMPARED:
            ds = [d[m] for d in diffs if d['joint'] == j and d[m] is not None]
            ra = [_num(r.get(m)) for r in rows_a if r['joint'] == j and m_item(m) in r['judged'].split()]
            rb = [_num(r.get(m)) for r in rows_b if r['joint'] == j and m_item(m) in r['judged'].split()]
            entry[m] = {'max_abs_diff': max((abs(x) for x in ds), default=None),
                        'ref_worst': max((x for x in ra if x is not None), default=None),
                        'other_worst': max((x for x in rb if x is not None), default=None)}
        out[j] = entry
    return out


def overall(sum_a, sum_b):
    if sum_a['result'] == 'FAIL' or sum_b['result'] == 'FAIL':
        return 'FAIL'
    if sum_a['result'] == 'INVALID' or sum_b['result'] == 'INVALID':
        return 'INVALID'
    return 'PASS'


def _f(v):
    if v is None:
        return '-'
    return 'inf' if math.isinf(v) else f'{v:.3f}'


def render(ref_dir, other_dir, criteria_path, crit, sum_a, sum_b, per_joint, result):
    lines = [f'compare: {result}',
             f'  ref   : {ref_dir}  ->  {sum_a["result"]} ({sum_a["evaluated"] - sum_a["failed"]}/{sum_a["expected_joint_steps"]} joint-steps)',
             f'  other : {other_dir}  ->  {sum_b["result"]} ({sum_b["evaluated"] - sum_b["failed"]}/{sum_b["expected_joint_steps"]} joint-steps)',
             f'  criteria: {criteria_path or "default"} -> ' + ', '.join(f'{k}={v}' for k, v in sorted(crit.items())),
             '',
             'per joint: max |other - ref| over steps  (ref worst / other worst)']
    header = f'{"joint":<14}' + ''.join(f'{label:<30}' for _, label in COMPARED) + 'failed ref/other'
    lines.append(header)
    for j, e in per_joint.items():
        cells = ''
        for m, _ in COMPARED:
            c = e[m]
            cells += f'{_f(c["max_abs_diff"]) + " (" + _f(c["ref_worst"]) + " / " + _f(c["other_worst"]) + ")":<30}'
        lines.append(f'{j:<14}{cells}{e["ref_failed"]}/{e["other_failed"]}')
    for tag, s in (('ref', sum_a), ('other', sum_b)):
        for fl in s['failures']:
            lines.append(f"{'INVALID' if fl.get('invalid') else 'FAIL'} [{tag}] step {fl['step']} {fl['name']} {fl['joint']}: {fl['reasons']}")
        for p in s['problems']:
            lines.append(f'INCOMPLETE [{tag}] {p}')
    return lines


def run(ref_dir, other_dir, criteria_path=None, out_dir=None):
    crit = load_criteria(criteria_path) if criteria_path else {}
    rows_a, sum_a = evaluate(ref_dir, crit)
    rows_b, sum_b = evaluate(other_dir, crit)
    diffs = compare(rows_a, rows_b)
    per_joint = summarize(diffs, rows_a, rows_b)
    result = overall(sum_a, sum_b)
    shown = dict(metrics.DEFAULT_CRITERIA, **crit)
    shown = {k: shown[k] for k in ('steady_error_deg', 'settling_time_s', 'overshoot_pct', 'amplitude_deg', 'limit_margin_deg')}
    lines = render(ref_dir, other_dir, criteria_path, shown, sum_a, sum_b, per_joint, result)
    if out_dir:
        os.makedirs(out_dir, exist_ok=True)
        with open(os.path.join(out_dir, 'compare.txt'), 'w') as f:
            f.write('\n'.join(lines) + '\n')
        payload = {'result': result, 'ref': ref_dir, 'other': other_dir, 'criteria_file': criteria_path, 'criteria': shown,
                   'ref_result': sum_a['result'], 'other_result': sum_b['result'], 'per_joint': per_joint, 'rows': diffs}
        with open(os.path.join(out_dir, 'compare.json'), 'w') as f:
            f.write(json.dumps(payload, indent=2, default=str).replace('Infinity', '"inf"'))
    return lines, result


def main(argv=None):
    argv = sys.argv[1:] if argv is None else argv
    argv = [a for a in argv if not a.startswith('--ros-args')]
    ap = argparse.ArgumentParser(prog='compare', description='compare two so101_eval run directories')
    ap.add_argument('ref')
    ap.add_argument('other')
    ap.add_argument('--criteria', help='criteria YAML applied to both runs (e.g. config/criteria_hardware.yaml)')
    ap.add_argument('--out', help='directory for compare.txt / compare.json (inputs are never modified)')
    try:
        a = ap.parse_args(argv)
    except SystemExit as e:
        return 2 if e.code else 0
    try:
        lines, result = run(a.ref, a.other, a.criteria, a.out)
    except (ValueError, OSError, yaml.YAMLError) as e:
        print(f'compare: {e}', file=sys.stderr)
        return 2
    print('\n'.join(lines))
    return {'PASS': 0, 'INVALID': 4}.get(result, 1)


if __name__ == '__main__':
    sys.exit(main())
