"""eval_vla の2回の出力が一致するかを判定する。

固定評価の前に、観察用タスク集で同一条件の実行を2回行い、結果が再現することを確認する。
推論の種（summary.provenance.observation_mode.inference_seed）が両方に記録され一致していること、
タスク集とチェックポイントが同一であること、タスク単位の成否・失敗段階・ステップ数が一致することを検査する。
--strict を付けると最終位置とトレース（dist, dist_xy, dz, grip）の完全一致も要求する。

使い方:
    python -m so101_rl_env.repro_check first.json second.json [--strict]

一致なら終了コード 0、不一致なら 1。
"""

import argparse
import json

_TASK_FIELDS = ('color', 'zone_color', 'block_pos')
_OUTCOME_FIELDS = ('success', 'failure_stage', 'steps')
_TRACE_KEYS = ('dist', 'dist_xy', 'dz', 'grip')


def _provenance(output):
    return (output.get('summary') or {}).get('provenance') or {}


def _seed(output):
    return (_provenance(output).get('observation_mode') or {}).get('inference_seed')


def _checkpoint(output):
    summary = output.get('summary') or {}
    provenance = _provenance(output)
    return provenance.get('checkpoint', summary.get('checkpoint'))


def _task_value(result, field):
    if field == 'zone_color':
        return result.get('zone_color', result.get('color'))
    return result.get(field)


def _strict_values(result):
    trace = result.get('trace') or {}
    values = {'final_object_pos': result.get('final_object_pos')}
    for key in _TRACE_KEYS:
        values[f'trace.{key}'] = trace.get(key)
    return values


def compare_outputs(first, second, strict=False):
    """2つの eval_vla 出力を比較し、判定結果の辞書を返す。"""
    reasons = []
    mismatches = []
    seeds = (_seed(first), _seed(second))

    if seeds[0] is None or seeds[1] is None:
        reasons.append('seed_unrecorded')
    elif seeds[0] != seeds[1]:
        reasons.append('seed_mismatch')
    if _provenance(first).get('tasks_sha256') != _provenance(second).get('tasks_sha256'):
        reasons.append('tasks_mismatch')
    if _checkpoint(first) != _checkpoint(second):
        reasons.append('checkpoint_mismatch')

    by_index = []
    for output in (first, second):
        results = output.get('results') or []
        by_index.append({result.get('index'): result for result in results})
    counts = (len(first.get('results') or []), len(second.get('results') or []))
    if counts[0] != counts[1] or by_index[0].keys() != by_index[1].keys():
        reasons.append('task_set_mismatch')

    fields = _TASK_FIELDS + _OUTCOME_FIELDS
    for index in sorted(by_index[0].keys() & by_index[1].keys(), key=lambda i: (str(type(i)), i)):
        a, b = by_index[0][index], by_index[1][index]
        pairs = [(field, _task_value(a, field), _task_value(b, field)) for field in fields]
        if strict:
            va, vb = _strict_values(a), _strict_values(b)
            pairs.extend((key, va[key], vb[key]) for key in va)
        for field, left, right in pairs:
            if left != right:
                mismatches.append(
                    {'index': index, 'field': field, 'first': left, 'second': right})

    return {
        'ok': not reasons and not mismatches,
        'reasons': reasons,
        'mismatches': mismatches,
        'n_tasks': counts[0] if counts[0] == counts[1] else counts,
        'seeds': seeds,
    }


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('first')
    parser.add_argument('second')
    parser.add_argument('--strict', action='store_true',
                        help='最終位置とトレースの完全一致も要求する')
    args = parser.parse_args(argv)
    outputs = []
    for path in (args.first, args.second):
        with open(path, encoding='utf-8') as handle:
            outputs.append(json.load(handle))
    verdict = compare_outputs(outputs[0], outputs[1], strict=args.strict)

    print(f'タスク数: {verdict["n_tasks"]}')
    print(f'推論の種: first={verdict["seeds"][0]} second={verdict["seeds"][1]}')
    print(f'モード: {"strict" if args.strict else "標準"}')
    print(f'判定: {"一致" if verdict["ok"] else "不一致"}')
    for reason in verdict['reasons']:
        print(f'理由: {reason}')
    for item in verdict['mismatches']:
        print(f'  index={item["index"]} {item["field"]}: '
              f'first={item["first"]!r} second={item["second"]!r}')
    return 0 if verdict['ok'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
