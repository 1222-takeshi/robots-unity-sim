"""完全状態の復元結果を比べる観測・検証の核（VLA-6 TA6 の道具）。

T1a の recovery_snapshot は控えと環境への復元を、TA12 の
conversion_check は変換済みエピソードと再生の照合を担う。本モジュールは
どちらも置き換えず、呼び出し側のアダプタが用意した採取時点・復元直後・
再生フレーム0の状態と、同一行動列を流した結果の記録だけを比べる。
環境・描画・推論は実行せず、試料の構成や合否も決めない。
"""

from copy import deepcopy
from fractions import Fraction
import math
import struct
import sys

_SAMPLE_KEYS = {'sample_id', 'case_label', 'captured', 'restored',
                'replay_frame0', 'reference_actions', 'restored_actions',
                'reference_trace', 'restored_trace'}


def _require(condition, message):
    if not condition:
        raise ValueError(message)


def _number(value):
    return (type(value) is int and abs(value) <= sys.float_info.max
            or type(value) is float and math.isfinite(value))


def _names(value, label, *, allow_empty=False):
    _require(isinstance(value, list) and (allow_empty or bool(value))
             and all(isinstance(v, str) and bool(v.strip()) for v in value)
             and len(set(value)) == len(value),
             f'{label}には重複のない文字列の列が必要です')
    return value


def _kind(value, label):
    if type(value) is bool:
        return ('bool',)
    if type(value) is int and _number(value):
        return ('int',)
    if type(value) is float and _number(value):
        return ('float',)
    if isinstance(value, str):
        return ('str',)
    if (isinstance(value, list) and bool(value)
            and all(_number(v) for v in value)):
        return ('vector', len(value))
    raise ValueError(f'{label}の型または値が不正です')


def _state_kinds(value, keys, label):
    _require(isinstance(value, dict) and set(value) == keys,
             f'{label}の状態キーが比較・除外の明示設定と一致しません')
    return {k: _kind(v, f'{label}.{k}') for k, v in value.items()}


def _actions(value, label):
    _require(isinstance(value, list)
             and all(isinstance(r, list) and bool(r)
                     and all(_number(v) for v in r) for r in value)
             and len({len(r) for r in value}) <= 1,
             f'{label}は有限な数値ベクトルの列が必要です')
    return value


def _trace(value, steps, label):
    _require(isinstance(value, list) and len(value) == steps,
             f'{label}の長さが行動列と一致しません')
    for i, entry in enumerate(value):
        _require(isinstance(entry, dict)
                 and entry.keys() == {'action_index', 'state', 'events'}
                 and type(entry['action_index']) is int
                 and entry['action_index'] == i
                 and isinstance(entry['events'], list)
                 and all(isinstance(v, str) and bool(v.strip())
                         for v in entry['events']),
                 f'{label}[{i}]には状態とイベント名の列が必要です')
    return value


def _diff(a, b, compared_keys, kinds, tolerances):
    numeric, exact, over = {}, [], []
    for key in compared_keys:
        kind = kinds[key][0]
        if kind in ('bool', 'str'):
            if a[key] != b[key]:
                exact.append(key)
        elif kind == 'int':
            numeric[key] = abs(a[key] - b[key])
            if numeric[key]:
                exact.append(key)
        else:
            pairs = (zip(a[key], b[key]) if kind == 'vector'
                     else [(a[key], b[key])])
            worst = max(abs(Fraction(x) - Fraction(y)) for x, y in pairs)
            try:
                numeric[key] = float(worst)
            except OverflowError:
                raise ValueError(f'{key}の差が浮動小数で表せません')
            if worst > Fraction(tolerances[key]):
                over.append(key)
    return {'numeric_max_abs_diff': numeric,
            'exact_mismatch_keys': exact, 'over_tolerance_keys': over}


def compare_state_restoration(samples, *, expected_sample_ids,
                              compared_keys, excluded_keys,
                              numeric_tolerances):
    """明示設定だけで復元記録を比べ、合否を含まない観測量を返す。

    期待する試料IDの列（件数と順序）、比較する属性、時計など除外する属性、
    比較する浮動小数・ベクトル属性ごとの許容値はすべて呼び出し側が明示し、
    既定値を持たない。状態のキーは比較と除外の合併と過不足なく一致する
    必要があり、除外属性も型・形・有限性は検査するが差は報告しない。
    整数・真偽値・文字列は完全一致かどうかを、浮動小数とベクトルは最大
    絶対差と明示許容値を超えたキーだけを報告する。行動列は長さも含め
    任意だが、基準側と復元側で型と浮動小数のビット表現まで同一でなければ
    拒否し、trace は action_index 順の、行動適用後の状態とイベント名の
    列を要求する。1回の呼び出しでは全試料が同じキー・型・形を持つ前提で、
    属性範囲の違う事例は呼び分ける。許容値との比較は有理数で正確に行い、
    報告する差は浮動小数へ丸める（表せない差は拒否する）。

    構造不正・欠損・非有限・型や形の不一致は ValueError で、部分結果は
    返さない。別環境で復元したこと、TCP-物体相対ベクトルの算出、事例
    ラベル（未付着・部分閉じ・付着直後など）の真実性、T1a スキーマに
    対する型・形の正しさ、イベントの抽出、記録した行動が実際に実行
    されたことはアダプタ側の責任であり、
    本モジュールは検証しない。TA6 の合格判定も行わない。
    """
    samples = deepcopy(samples)
    expected_sample_ids = _names(deepcopy(expected_sample_ids),
                                 'expected_sample_ids')
    compared_keys = _names(deepcopy(compared_keys), 'compared_keys')
    excluded_keys = _names(deepcopy(excluded_keys), 'excluded_keys',
                           allow_empty=True)
    numeric_tolerances = deepcopy(numeric_tolerances)
    _require(not set(compared_keys) & set(excluded_keys),
             '比較と除外の属性が重なっています')
    keys = set(compared_keys) | set(excluded_keys)
    _require(isinstance(samples, list) and bool(samples)
             and all(isinstance(v, dict) and v.keys() == _SAMPLE_KEYS
                     for v in samples),
             '試料のキーが一致しません')
    for sample in samples:
        for key in ('sample_id', 'case_label'):
            _require(isinstance(sample[key], str)
                     and bool(sample[key].strip()),
                     f'{key}には空白だけではない文字列が必要です')
    _require([v['sample_id'] for v in samples] == expected_sample_ids,
             '試料IDの件数または順序が明示設定と一致しません')

    kinds = _state_kinds(samples[0]['captured'], keys, 'captured')
    numeric_keys = {k for k in compared_keys
                    if kinds[k][0] in ('float', 'vector')}
    _require(isinstance(numeric_tolerances, dict)
             and set(numeric_tolerances) == numeric_keys
             and all(_number(v) and v >= 0
                     for v in numeric_tolerances.values()),
             'numeric_tolerancesは比較する浮動小数・ベクトル属性'
             'ごとの有限な非負の値が必要です')

    rows = []
    for sample in samples:
        label = sample['sample_id']
        actions = _actions(sample['reference_actions'],
                           f'{label}.reference_actions')
        other = _actions(sample['restored_actions'],
                         f'{label}.restored_actions')
        def action_key(rows):
            return [[(type(v), struct.pack('>d', v)
                      if type(v) is float else v) for v in r]
                    for r in rows]

        _require(action_key(actions) == action_key(other),
                 f'{label}の行動列が基準側と復元側で一致しません')
        traces = {name: _trace(sample[name], len(actions), f'{label}.{name}')
                  for name in ('reference_trace', 'restored_trace')}
        states = {name: sample[name] for name in
                  ('captured', 'restored', 'replay_frame0')}
        labelled = [(f'{label}.{name}', state)
                    for name, state in states.items()]
        labelled += [(f'{label}.{name}[{i}]', entry['state'])
                     for name, trace in traces.items()
                     for i, entry in enumerate(trace)]
        for state_label, state in labelled:
            _require(_state_kinds(state, keys, state_label) == kinds,
                     f'{state_label}の型または形が採取時点と一致しません')

        def diff(a, b):
            return _diff(a, b, compared_keys, kinds, numeric_tolerances)

        rows.append({
            'sample_id': label, 'case_label': sample['case_label'],
            'captured_vs_restored': diff(states['captured'],
                                         states['restored']),
            'captured_vs_replay_frame0': diff(states['captured'],
                                              states['replay_frame0']),
            'restored_vs_replay_frame0': diff(states['restored'],
                                              states['replay_frame0']),
            'action_steps': len(actions),
            'trace': [{'step': i,
                       'state': diff(ref['state'], got['state']),
                       'events_equal': ref['events'] == got['events'],
                       'reference_events': ref['events'],
                       'restored_events': got['events']}
                      for i, (ref, got) in enumerate(zip(
                          traces['reference_trace'],
                          traces['restored_trace']))]})
    return {'compared_keys': compared_keys, 'excluded_keys': excluded_keys,
            'numeric_tolerances': numeric_tolerances,
            'samples': len(rows), 'rows': rows}
