"""
候補から採用までの段階別ファネルを層ごとに数える観測核.

設計 §7 のうち段階をまたぐ件数だけを扱う。区間内の軸別計数
(recovery_harvest_summary)、開始済み教師試行の完遂率
(teacher_completion_report)、盤面候補順と層別棄却 (board_stratum_report)、
採取済み分布 (harvest_distribution_report) は対象外。
"""

import math

from .board_adoption import _require_text
from .board_instructions import _sequence
from .exclusion_manifest import _require

SCHEMA_VERSION = 1

_DISPOSITIONS = (
    'unobserved', 'not_started', 'pending', 'rejected', 'adopted')
_RECORD_KEYS = (
    'candidate_id', 'values', 'is_reserve', 'disposition',
    'reached_stage', 'rejection_stage', 'reason_code', 'metrics')


def _text(value, label):
    _require(type(value) is str, f'{label}には文字列が必要です')
    _require_text(value, label)
    return value


def _texts(value, label, *, minimum=0):
    items = [_text(item, label) for item in _sequence(value, label)]
    _require(len(items) >= minimum, f'{label}は{minimum}件以上必要です')
    _require(len(set(items)) == len(items), f'{label}が重複しています')
    return items


def _fields(value, keys, label):
    """キーの完全一致を確認し、指定キーで組み直した dict を返す."""
    # サブクラスは反復や比較で任意の例外を出せるため、型の完全一致を求める。
    _require(type(value) is dict, f'{label}には dict が必要です')
    _require(all(type(key) is str for key in value),
             f'{label}のキーには文字列が必要です')
    _require(set(value) == set(keys), f'{label}のキーが一致しません')
    return {key: value[key] for key in keys}


def _parse_axes(axes):
    parsed = {}
    for item in _sequence(axes, 'axes'):
        item = _fields(item, ('axis', 'values'), 'axes の要素')
        name = _text(item['axis'], 'axis')
        _require(name not in parsed, 'axis が重複しています')
        parsed[name] = _texts(item['values'], 'axis の values', minimum=1)
    _require(bool(parsed), 'axes は1件以上必要です')
    return parsed


def _parse_values(value, axes):
    """軸の値の組を検査し、(組み直した dict, 層のキー) を返す."""
    values = _fields(value, axes, 'values')
    for name, allowed in axes.items():
        _require(_text(values[name], name) in allowed,
                 f'{name}の値が設定外です')
    return values, tuple(values.values())


def _parse_strata(strata, axes):
    parsed = {}
    for item in _sequence(strata, 'strata'):
        item = _fields(item, ('values', 'target'), 'strata の要素')
        values, key = _parse_values(item['values'], axes)
        target = item['target']
        _require(type(target) is int and target >= 0,
                 'target には0以上の整数が必要です')
        _require(key not in parsed, '層が重複しています')
        parsed[key] = {'values': values, 'target': target}
    _require(bool(parsed), 'strata は1件以上必要です')
    return parsed


def _parse_record(record, axes, strata, stages, reason_codes, metric_names):
    """候補1件を検査し、(層のキー, 組み直した記録) を返す."""
    row = _fields(record, _RECORD_KEYS, 'record')
    _text(row['candidate_id'], 'candidate_id')
    _, key = _parse_values(row['values'], axes)
    _require(key in strata, '宣言されていない層です')
    _require(type(row['is_reserve']) is bool, 'is_reserve には bool が必要です')
    disposition = _text(row['disposition'], 'disposition')
    _require(disposition in _DISPOSITIONS, '未知の disposition です')
    row['metrics'] = _fields(row['metrics'], metric_names, 'metrics')
    for name, metric in row['metrics'].items():
        _require(metric is None or type(metric) is int
                 or (type(metric) is float and math.isfinite(metric)),
                 f'指標 {name} には None か有限数値が必要です')
    reached = row['reached_stage']
    if reached is not None:
        _require(_text(reached, 'reached_stage') in stages,
                 'reached_stage が設定外です')
    rejection, reason = row['rejection_stage'], row['reason_code']

    if disposition == 'rejected':
        _require(_text(rejection, 'rejection_stage') in stages,
                 'rejection_stage が設定外です')
        _require(_text(reason, 'reason_code') in reason_codes,
                 'reason_code が設定外です')
        index = stages.index(rejection)
        _require(reached == (stages[index - 1] if index else None),
                 'reached_stage は棄却段階の直前である必要があります')
        return key, row

    _require(rejection is None and reason is None,
             '棄却以外では棄却段階と理由コードを指定できません')
    if disposition == 'pending':
        _require(reached is not None and reached != stages[-1],
                 'pending の reached_stage は最終段階より前が必要です')
    elif disposition == 'adopted':
        _require(reached == stages[-1],
                 'adopted の reached_stage は最終段階が必要です')
    else:
        _require(reached is None,
                 '未観測・未着手では reached_stage を指定できません')
        if disposition == 'unobserved':
            _require(all(v is None for v in row['metrics'].values()),
                     '未観測の候補には指標値を指定できません')
    return key, row


def _rate(count, denominator):
    return count / denominator if denominator else None


def _stage_rows(rows, stages, reason_codes):
    # 到達済みの最終段階の位置。どの段にも未到達なら -1。
    depths = [-1 if row['reached_stage'] is None
              else stages.index(row['reached_stage']) for row in rows]
    result = []
    denominator = len(rows)
    for index, stage in enumerate(stages):
        reached = sum(depth >= index for depth in depths)
        reasons = [row['reason_code'] for row in rows
                   if row['rejection_stage'] == stage]
        rejected = len(reasons)
        result.append({
            'stage': stage, 'denominator': denominator,
            'reached': reached, 'rejected': rejected,
            'not_attempted': denominator - reached - rejected,
            'rejection_rate': _rate(rejected, denominator),
            'reached_rate': _rate(reached, denominator),
            'rejected_by_reason': {
                code: reasons.count(code) for code in reason_codes},
        })
        denominator = reached
    return result


def _metric_group(rows, name):
    values = [
        {'candidate_id': row['candidate_id'], 'value': row['metrics'][name]}
        for row in rows if row['metrics'][name] is not None]
    return {'total': len(rows), 'missing': len(rows) - len(values),
            'values': values}


def _stratum_report(stratum, rows, stages, reason_codes, metric_names,
                    start_index, success_index):
    found = [row['disposition'] for row in rows]
    reserves = [row['disposition'] for row in rows if row['is_reserve']]
    stage_rows = _stage_rows(rows, stages, reason_codes)
    start = stage_rows[start_index]
    eligible, started = start['denominator'], start['reached']
    succeeded = stage_rows[success_index]['reached']
    adopted, target = found.count('adopted'), stratum['target']
    return {
        'values': dict(stratum['values']), 'target': target,
        'candidates': len(rows),
        'dispositions': {name: found.count(name) for name in _DISPOSITIONS},
        'stages': stage_rows,
        'teacher': {
            'eligible': eligible, 'started': started, 'succeeded': succeeded,
            'success_rate': _rate(succeeded, started),
            'not_started': eligible - started,
            'rejected_at_start': start['rejected'],
            # 開始段が先頭段なら、未観測と未着手の件数がここに入る。
            'pending_before_start': start['not_attempted'],
        },
        'reserves': {
            'primary_total': len(rows) - len(reserves),
            'reserve_total': len(reserves),
            'reserve_consumed': sum(
                d in ('pending', 'rejected', 'adopted') for d in reserves),
            'reserve_not_started': reserves.count('not_started'),
            'reserve_unobserved': reserves.count('unobserved'),
        },
        'adopted': adopted, 'shortage': max(target - adopted, 0),
        'surplus': max(adopted - target, 0),
        'metrics': {name: {
            group: _metric_group(
                [row for row in rows if row['disposition'] == group], name)
            for group in ('adopted', 'rejected')} for name in metric_names},
    }


def selection_funnel_report(records, *, axes, strata, stages, reason_codes,
                            metric_names, teacher_started_stage,
                            teacher_succeeded_stage):
    """
    候補記録を層ごとの段階別ファネルに集計する.

    records は候補1件につき1行の列 (0件も可)。キーは _RECORD_KEYS、
    disposition は _DISPOSITIONS のいずれか。axes は {'axis', 'values'}、
    strata は {'values', 'target'} の列。stages は順序つきの進行段階
    (2件以上) で、位置除外のような退出は次の進行段階での棄却として表す。
    教師の成功段階は開始段階より後に限る。入力の不整合は ValueError。

    各段の分母は、先頭段が層の候補総数、以降が直前段の到達数で、
    分母 = 到達 + 棄却 + 未試行 が成り立つ。分母0の率は None。
    教師成功率は成功数 / 開始数で、未開始は失敗に含めない。
    不足と超過は層ごとに数える。指標は採用群と棄却群の生値・母数・欠測数。

    保証するのは入力記録と設定の整合性および計数だけである。記録の真正性、
    分類・採取・教師結果の正しさ、抽選順・予備繰り上げの正しさ、状態や
    画像の実体は検証しない。
    """
    axes = _parse_axes(axes)
    strata = _parse_strata(strata, axes)
    stages = _texts(stages, 'stages', minimum=2)
    reason_codes = _texts(reason_codes, 'reason_codes')
    metric_names = _texts(metric_names, 'metric_names')
    start = _text(teacher_started_stage, 'teacher_started_stage')
    success = _text(teacher_succeeded_stage, 'teacher_succeeded_stage')
    _require(start in stages and success in stages,
             '教師の段階が stages にありません')
    start_index, success_index = stages.index(start), stages.index(success)
    _require(start_index < success_index,
             '教師の成功段階は開始段階より後が必要です')

    grouped = {key: [] for key in strata}
    seen = set()
    for record in _sequence(records, 'records'):
        key, row = _parse_record(
            record, axes, strata, stages, reason_codes, metric_names)
        _require(row['candidate_id'] not in seen,
                 'candidate_id が重複しています')
        seen.add(row['candidate_id'])
        grouped[key].append(row)

    return {
        'schema_version': SCHEMA_VERSION,
        'stages': list(stages),
        'strata': [
            _stratum_report(
                stratum, grouped[key], stages, reason_codes, metric_names,
                start_index, success_index)
            for key, stratum in strata.items()],
    }
