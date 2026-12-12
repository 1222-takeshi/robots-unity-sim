"""隔離ステージングの変換結果と完全状態からの再生を照合する核。

既存の verify_dataset は引き継ぎ状態の持ち上げ・解放属性を既定値で
構成し、check_vla2_dataset は特定の列・配分・画像許容範囲に固定されて
いる。本モジュールはどちらも置き換えず、呼び出し側のアダプタが写した
エピソード記録だけを対象に、未確定の列の正式形・許容値・試料数を
固定しない照合を提供する。実データの変換・描画・推論・正式評価は
行わない。
"""

from copy import deepcopy
from fractions import Fraction
import hashlib
import math
import re
import sys

from .run_manifest import canonical_json_bytes

_EPISODE_KEYS = {'episode_id', 'instruction', 'columns', 'image_sha256',
                 'start_state', 'final_state'}
_SHA256 = re.compile(r'[0-9a-f]{64}\Z')


def _require(condition, message):
    if not condition:
        raise ValueError(message)


def _number(value):
    return (type(value) is int and abs(value) <= sys.float_info.max
            or type(value) is float and math.isfinite(value))


def _text(value, label):
    _require(isinstance(value, str) and bool(value.strip()),
             f'{label}には空白だけではない文字列が必要です')
    return value


def _state(value, state_keys, label):
    _require(isinstance(value, dict) and set(value) == set(state_keys),
             f'{label}の状態キーが明示設定と一致しません')
    for key, item in value.items():
        _require(type(item) is bool or _number(item)
                 or isinstance(item, str)
                 or (isinstance(item, list) and bool(item)
                     and all(_number(v) for v in item)),
                 f'{label}.{key}の型または値が不正です')
    return value


def _episode(value, column_order, state_keys, label):
    _require(isinstance(value, dict) and value.keys() == _EPISODE_KEYS,
             f'{label}のキーが一致しません')
    _text(value['episode_id'], 'episode_id')
    _text(value['instruction'], 'instruction')
    columns = value['columns']
    _require(isinstance(columns, dict)
             and list(columns) == column_order,
             f'{label}の列順が明示設定と一致しません')
    lengths = set()
    for name, rows in columns.items():
        _require(isinstance(rows, list) and bool(rows)
                 and all(isinstance(r, list) and bool(r)
                         and all(_number(v) for v in r) for r in rows)
                 and len({len(r) for r in rows}) == 1,
                 f'{label}の列{name}が有限な数値の行列ではありません')
        lengths.add(len(rows))
    _require(len(lengths) == 1, f'{label}の列ごとのフレーム数が違います')
    images = value['image_sha256']
    _require(isinstance(images, list) and len(images) == lengths.pop()
             and all(isinstance(v, str) and _SHA256.match(v)
                     for v in images),
             f'{label}の画像指紋がフレームと対応しません')
    _state(value['start_state'], state_keys, f'{label}.start_state')
    _state(value['final_state'], state_keys, f'{label}.final_state')
    return value


def episode_fingerprint(episode):
    """列順を含む正規化 JSON の SHA-256 を返す（検証は照合側で行う）。"""
    _require(isinstance(episode, dict)
             and isinstance(episode.get('columns'), dict),
             'episodeには列の辞書が必要です')
    payload = {'column_order': list(episode['columns']),
               'episode': episode}
    return hashlib.sha256(canonical_json_bytes(payload)).hexdigest()


def _state_diff(expected, actual, tolerance, label):
    _require(expected.keys() == actual.keys(),
             f'{label}の状態キーに過不足があります')
    worst = Fraction(0)
    for key, want in expected.items():
        got = actual[key]
        if type(want) in (bool, str, int):
            _require(type(got) is type(want) and got == want,
                     f'{label}.{key}が一致しません')
        elif isinstance(want, list):
            _require(isinstance(got, list) and len(got) == len(want),
                     f'{label}.{key}の形が一致しません')
            worst = max([worst] + [abs(Fraction(a) - Fraction(b))
                                   for a, b in zip(want, got)])
        else:
            _require(type(got) is float,
                     f'{label}.{key}の型が一致しません')
            worst = max(worst, abs(Fraction(want) - Fraction(got)))
    _require(worst <= Fraction(tolerance),
             f'{label}の数値差{float(worst)}が明示許容値を超えます')
    return float(worst)


def check_conversion(source, converted, *, expected_episode_ids,
                     column_order, action_column, state_keys,
                     numeric_tolerance, expected_fingerprints,
                     registration_mismatches, replay):
    """明示設定だけで変換・再生・模擬登録照合を行い、観測量を返す。

    期待IDの順序・列順・行動列・完全状態キー・数値許容値・期待指紋は
    すべて呼び出し側が明示し、
    既定値を持たない。registration_mismatches は模擬登録の照合結果
    （不一致理由の列）だけを返す注入関数で、不一致があれば再生前に
    止める。replay は開始状態の写しと変換後の行動列の写しを受け、
    復元直後と終端の完全状態を返す注入関数である。開始状態のキーに
    過不足があれば部分状態の再生を拒否するが、復元直後の環境から
    状態を取得すること自体はアダプタ側の責任である。

    エピソード数と順序・指示・列順と形・画像指紋の対応・指紋・開始と
    終端状態の不一致、欠損・非有限・型不正は ValueError で、部分結果は
    返さない。保証するのは入力記録同士と注入関数の結果の整合性のみで、
    変換器や環境そのものの正しさ、画像実体が指紋の描画であること、
    登録の真正性、試料の代表性は検証しない。合格判定も行わない。
    """
    source, converted = deepcopy(source), deepcopy(converted)
    expected_episode_ids = deepcopy(expected_episode_ids)
    column_order, state_keys = deepcopy(column_order), deepcopy(state_keys)
    expected_fingerprints = deepcopy(expected_fingerprints)
    for value, label in ((expected_episode_ids, 'expected_episode_ids'),
                         (state_keys, 'state_keys')):
        _require(isinstance(value, list) and bool(value)
                 and all(isinstance(v, str) and v for v in value)
                 and len(set(value)) == len(value),
                 f'{label}には重複のない文字列の列が必要です')
    _require(isinstance(column_order, list) and bool(column_order)
             and all(isinstance(v, str) and v for v in column_order)
             and len(set(column_order)) == len(column_order),
             'column_orderには重複のない列名の列が必要です')
    _require(action_column in column_order,
             'action_columnがcolumn_orderにありません')
    _require(_number(numeric_tolerance) and numeric_tolerance >= 0,
             'numeric_toleranceには有限な非負の数値が必要です')
    _require(callable(registration_mismatches) and callable(replay),
             '照合と再生には注入関数が必要です')
    _require(isinstance(source, list) and isinstance(converted, list)
             and bool(source) and len(source) == len(converted),
             '変換前後のエピソード数が一致しません')
    source = [_episode(v, column_order, state_keys, f'source[{i}]')
              for i, v in enumerate(source)]
    converted = [_episode(v, column_order, state_keys, f'converted[{i}]')
                 for i, v in enumerate(converted)]
    ids = [v['episode_id'] for v in source]
    _require(ids == expected_episode_ids
             and ids == [v['episode_id'] for v in converted],
             'エピソードIDの重複または順序の不一致があります')
    _require(isinstance(expected_fingerprints, dict)
             and set(expected_fingerprints) == set(ids)
             and all(isinstance(v, str) and _SHA256.match(v)
                     for v in expected_fingerprints.values()),
             'expected_fingerprintsがエピソードと対応しません')
    mismatches = registration_mismatches()
    _require(isinstance(mismatches, (list, tuple))
             and all(isinstance(v, str) and v for v in mismatches),
             '模擬登録照合は不一致理由の列を返す必要があります')
    _require(not mismatches,
             f'模擬登録照合で不一致があります: {list(mismatches)}')

    rows = []
    for want, got in zip(source, converted):
        label = want['episode_id']
        _require(want['instruction'] == got['instruction']
                 and want['image_sha256'] == got['image_sha256'],
                 f'{label}の指示または画像対応が一致しません')
        _require(episode_fingerprint(got)
                 == expected_fingerprints[label],
                 f'{label}の指紋が期待値と一致しません')
        worst = Fraction(0)
        for name in column_order:
            a, b = want['columns'][name], got['columns'][name]
            _require(len(a) == len(b)
                     and len(a[0]) == len(b[0]),
                     f'{label}の列{name}の形が一致しません')
            worst = max([worst] + [abs(Fraction(x) - Fraction(y))
                                   for r, s in zip(a, b)
                                   for x, y in zip(r, s)])
        _require(worst <= Fraction(numeric_tolerance),
                 f'{label}の列の数値差{float(worst)}が明示許容値を超えます')
        worst = float(worst)
        start = _state_diff(want['start_state'], got['start_state'],
                            numeric_tolerance, f'{label}.start_state')
        _state_diff(want['final_state'], got['final_state'],
                    numeric_tolerance, f'{label}.final_state')
        result = replay(deepcopy(got['start_state']),
                        deepcopy(got['columns'][action_column]))
        _require(isinstance(result, dict)
                 and result.keys() == {'start_state', 'final_state'},
                 '再生は開始と終端の完全状態を返す必要があります')
        replayed_start = _state_diff(
            got['start_state'],
            _state(result['start_state'], state_keys, 'replay.start_state'),
            numeric_tolerance, f'{label}.replay_start')
        replayed_final = _state_diff(
            got['final_state'],
            _state(result['final_state'], state_keys, 'replay.final_state'),
            numeric_tolerance, f'{label}.replay_final')
        rows.append({'episode_id': label,
                     'frames': len(got['image_sha256']),
                     'max_column_diff': worst,
                     'max_start_diff': max(start, replayed_start),
                     'max_replay_final_diff': replayed_final})
    return {'episodes': len(rows),
            'frames': sum(r['frames'] for r in rows), 'rows': rows}
