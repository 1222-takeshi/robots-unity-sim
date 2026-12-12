"""分類済みの2回分を突き合わせ、決定性に関する生の観測を返す。

範囲と限界:

- 渡された記録だけを扱う。
- 記録の真正性、2回が同一の記録を再分類したものであること、
  分類や採取トリガの正しさ、対象タスクの代表性は検証しない。
- 閾値、分類式、採取トリガ規則 (距離閾値、同値処理、初回/複数侵入の扱い)、
  試料数、許容不一致数、合否はいずれも定めない。
- 出力は受入判定ではない。解釈は呼び出し側が行う。

不一致、未分類、重複分類、未知ラベル、対象外タスクは観測であり、
エラーにしない。入力の構造が不正な場合のみ ValueError を送出する。
"""

from .board_adoption import _require_text
from .exclusion_manifest import _require

_CASE_KEYS = frozenset({'case_id', 'task_ids'})
_RECORD_KEYS = frozenset({'task_id', 'classification', 'harvest_steps'})


def _ordered_list(value, name):
    """順序を持つ入力を複製する。

    list と tuple だけを受け、集合 (重複が見えない) とイテレータ
    (2回分で共有すると片方が空になり偽の不一致になる) は拒否する。
    """
    _require(type(value) in (list, tuple),
             f'{name} には list または tuple が必要です')
    return list(value)


def _text(value, name):
    """正確な str 型の非空白文字列だけを受ける。"""
    _require(type(value) is str, f'{name} には文字列が必要です')
    _require_text(value, name)
    return value


def _unique_texts(value, name):
    """空でなく重複のない非空白文字列のリストにする。"""
    texts = _ordered_list(value, name)
    _require(bool(texts), f'{name} が空です')
    for text in texts:
        _text(text, name)
    _require(len(set(texts)) == len(texts), f'{name} に重複があります')
    return texts


def _require_keys(item, keys, name):
    _require(
        type(item) is dict and set(item) == keys,
        f'{name} は {sorted(keys)} のキーだけを持つ dict が必要です',
    )


def _read_cases(boundary_cases, expected):
    """境界ケースを検証して複製する。"""
    cases = []
    seen = set()
    for item in _ordered_list(boundary_cases, 'boundary_cases'):
        _require_keys(item, _CASE_KEYS, 'boundary_cases の要素')
        case_id = item['case_id']
        _text(case_id, 'case_id')
        _require(case_id not in seen, f'case_id が重複しています: {case_id}')
        seen.add(case_id)
        task_ids = _unique_texts(item['task_ids'], 'task_ids')
        outside = [t for t in task_ids if t not in expected]
        _require(not outside, f'対象外のタスクが境界ケースにあります: {outside}')
        cases.append({'case_id': case_id, 'task_ids': task_ids})
    return cases


def _read_records(records, name):
    """分類記録を検証して複製する。"""
    rows = []
    for item in _ordered_list(records, name):
        _require_keys(item, _RECORD_KEYS, f'{name} の要素')
        _text(item['task_id'], 'task_id')
        _text(item['classification'], 'classification')
        steps = _ordered_list(item['harvest_steps'], 'harvest_steps')
        _require(
            all(type(s) is int and s >= 0 for s in steps),
            'harvest_steps は0以上の整数が必要です',
        )
        rows.append({**item, 'harvest_steps': steps})
    return rows


def _observe_task(rows, allowed):
    """1タスク分の行から1回分の観測を作る。"""
    labels = [row['classification'] for row in rows]
    steps = [step for row in rows for step in row['harvest_steps']]
    return {
        'classification_count': len(labels),
        'classifications': labels,
        'unknown_classifications': [x for x in labels if x not in allowed],
        'harvest_count': len(steps),
        'harvest_steps': steps,
    }


def _observe_run(rows, expected, allowed):
    """タスクごとの観測と、1回分の要約を返す。"""
    grouped = {task_id: [] for task_id in expected}
    unexpected = {}
    for row in rows:
        if row['task_id'] in grouped:
            grouped[row['task_id']].append(row)
        else:
            unexpected[row['task_id']] = None
    observed = {t: _observe_task(grouped[t], allowed) for t in expected}
    conditions = {
        'unclassified': lambda o: o['classification_count'] == 0,
        'duplicate_classification': lambda o: o['classification_count'] > 1,
        'unknown_classification': lambda o: bool(o['unknown_classifications']),
        'no_harvest': lambda o: o['harvest_count'] == 0,
        'multiple_harvest': lambda o: o['harvest_count'] > 1,
    }
    summary = {'record_count': len(rows)}
    for key, matches in conditions.items():
        ids = [t for t in expected if matches(observed[t])]
        summary.update(_id_list(key, ids))
    summary.update(_id_list('unexpected', list(unexpected)))
    return observed, summary


def _id_list(key, ids):
    return {f'{key}_task_ids': ids, f'{key}_count': len(ids)}


def _compare_task(task_id, first, second):
    return {
        'task_id': task_id,
        'first': first,
        'second': second,
        'classification_mismatch': (
            first['classifications'] != second['classifications']
        ),
        'harvest_mismatch': first['harvest_steps'] != second['harvest_steps'],
    }


def _mismatches(task_ids, compared):
    """指定順のタスクについて、不一致の ID リストを返す。"""
    by_class = [
        t for t in task_ids if compared[t]['classification_mismatch']
    ]
    by_harvest = [t for t in task_ids if compared[t]['harvest_mismatch']]
    either = [t for t in task_ids if t in by_class or t in by_harvest]
    return {
        'classification_mismatch_task_ids': by_class,
        'harvest_mismatch_task_ids': by_harvest,
        'mismatch_task_ids': either,
    }


def report_classification_determinism(
    expected_task_ids,
    allowed_classifications,
    boundary_cases,
    first_records,
    second_records,
):
    """2回分の分類結果を比較し、生の観測を dict で返す。

    入力は変更せず、返すリストは入力から独立している。
    構造が不正な場合は ValueError を送出する。
    """
    expected = _unique_texts(expected_task_ids, 'expected_task_ids')
    allowed = set(
        _unique_texts(allowed_classifications, 'allowed_classifications')
    )
    cases = _read_cases(boundary_cases, set(expected))
    first_rows = _read_records(first_records, 'first_records')
    second_rows = _read_records(second_records, 'second_records')
    first, first_summary = _observe_run(first_rows, expected, allowed)
    second, second_summary = _observe_run(second_rows, expected, allowed)
    compared = {
        t: _compare_task(t, first[t], second[t]) for t in expected
    }
    overall = _mismatches(expected, compared)
    report = {
        'tasks': [compared[t] for t in expected],
        'first': first_summary,
        'second': second_summary,
    }
    for key in ('classification_mismatch', 'harvest_mismatch', 'mismatch'):
        report.update(_id_list(key, overall[f'{key}_task_ids']))
    report['boundary_cases'] = []
    for case in cases:
        found = _mismatches(case['task_ids'], compared)
        count = len(found['mismatch_task_ids'])
        report['boundary_cases'].append(
            {**case, **found, 'mismatch_count': count}
        )
    return report
