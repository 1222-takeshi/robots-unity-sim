"""エピソード索引と sidecar 行の整合を照合する核。

conversion_check は変換前後のエピソード本体・列・再生を照合するが、
ソース区分、元ステップ、再生用 env_step、引き継ぎ状態の sidecar は
扱わない。本モジュールは本体を再検証せず、呼び出し側のアダプタが写した
索引と sidecar 行だけを対象に、未確定のソース名・件数・配分・状態キー・
再生ステップの具体値・順序規則を固定しない照合を提供する。実データの
変換・描画・推論・登録・学習・評価は行わない。
"""

import math
import re
import sys

_COMMON_KEYS = ('episode_id', 'source', 'instruction', 'frame_count',
                'fingerprint')
_EPISODE_KEYS = set(_COMMON_KEYS)
_SIDECAR_KEYS = _EPISODE_KEYS | {'original_step', 'replay_env_step',
                                 'handover_state'}
_SHA256 = re.compile(r'[0-9a-f]{64}')


def _require(condition, message):
    if not condition:
        raise ValueError(message)


def _number(value):
    return (type(value) is int and abs(value) <= sys.float_info.max
            or type(value) is float and math.isfinite(value))


def _text(value, label):
    _require(type(value) is str and bool(value.strip()),
             f'{label}には空白だけではない文字列が必要です')


def _step(value, label):
    _require(type(value) is int and value >= 0,
             f'{label}には非負の整数が必要です')


def _names(value, label, *, allow_empty=False):
    _require(type(value) is list and (allow_empty or bool(value)),
             f'{label}には{"" if allow_empty else "空でない"}listが必要です')
    for item in value:
        _text(item, f'{label}の要素')
    _require(len(set(value)) == len(value), f'{label}に重複があります')


def _record(value, keys, label):
    _require(type(value) is dict
             and all(type(k) is str for k in value)
             and set(value) == keys,
             f'{label}のキーが一致しません')


def _common(row, sources, label):
    _text(row['episode_id'], f'{label}.episode_id')
    _text(row['instruction'], f'{label}.instruction')
    _require(type(row['source']) is str and row['source'] in sources,
             f'{label}.sourceが明示されたソースにありません')
    _require(type(row['frame_count']) is int and row['frame_count'] > 0,
             f'{label}.frame_countには正の整数が必要です')
    _require(type(row['fingerprint']) is str
             and _SHA256.fullmatch(row['fingerprint']) is not None,
             f'{label}.fingerprintは小文字16進64桁が必要です')


def _state(value, state_keys, label):
    _record(value, set(state_keys), label)
    for key, item in value.items():
        _require(type(item) is bool or _number(item)
                 or type(item) is str
                 or (type(item) is list and bool(item)
                     and all(_number(v) for v in item)),
                 f'{label}.{key}の型または値が不正です')


def _index_episodes(episodes, sources):
    _require(type(episodes) is list, 'episodesにはlistが必要です')
    indexed = {}
    for i, episode in enumerate(episodes):
        label = f'episodes[{i}]'
        _record(episode, _EPISODE_KEYS, label)
        _common(episode, sources, label)
        episode_id = episode['episode_id']
        _require(episode_id not in indexed,
                 f'{label}のepisode_idが重複しています')
        indexed[episode_id] = episode
    return indexed


def _index_sidecar(sidecar_rows, indexed, sources, harvest_sources,
                   state_keys):
    _require(type(sidecar_rows) is list, 'sidecar_rowsにはlistが必要です')
    rows = {}
    for i, row in enumerate(sidecar_rows):
        label = f'sidecar_rows[{i}]'
        _record(row, _SIDECAR_KEYS, label)
        # 1 == True のような比較をすり抜けないよう、型を先に確認する
        _common(row, sources, label)
        episode_id = row['episode_id']
        _require(episode_id not in rows,
                 f'{label}のepisode_idが重複しています')
        _require(episode_id in indexed,
                 f'{label}に対応するエピソードがありません')
        for key in _COMMON_KEYS:
            _require(row[key] == indexed[episode_id][key],
                     f'{label}.{key}がエピソードと一致しません')
        _step(row['replay_env_step'], f'{label}.replay_env_step')
        original, state = row['original_step'], row['handover_state']
        _require((original is None) == (state is None),
                 f'{label}のoriginal_stepとhandover_stateは'
                 '両方あるか両方Noneである必要があります')
        if original is None:
            _require(row['source'] not in harvest_sources,
                     f'{label}は採取項目が必須のソースです')
        else:
            _step(original, f'{label}.original_step')
            _state(state, state_keys, f'{label}.handover_state')
        rows[episode_id] = row
    _require(rows.keys() == indexed.keys(),
             'sidecar行が欠けているエピソードがあります')
    return rows


def check_sidecar_consistency(episodes, sidecar_rows, *, sources,
                              harvest_sources, state_keys):
    """エピソード索引と sidecar 行を照合し、ソース別の観測量を返す。

    sources（ソース名の一覧）、harvest_sources（original_step と
    handover_state の組を必須とするソース）、state_keys（引き継ぎ状態の
    キー）はすべて呼び出し側が明示し、既定値を持たない。

    episodes の各行は episode_id、source、instruction、frame_count、
    fingerprint を持つ。sidecar_rows の各行はそれらに加えて
    original_step、replay_env_step、handover_state を持ち、共通欄は
    対応するエピソードと完全に一致する必要がある。original_step と
    handover_state は両方あるか両方 None で、harvest_sources 以外の
    ソースではどちらでもよい。original_step と replay_env_step は別の欄
    であり、値が異なることは要求しない。行順の違いは拒否せず、
    sidecar_order_matches として返す。

    構造の不正や不一致は ValueError で、部分結果は返さない。入力は
    変更しない。保証するのは入力記録同士の整合のみで、記録の真正性、
    handover_state が実環境の完全状態であること、指紋が実体に対応する
    こと、抽選・採取・教師の結果、試料の代表性は検証しない。合格判定も
    行わない。ソース名・件数・配分・状態キー・再生ステップの具体値・
    順序規則は固定しない。
    """
    _names(sources, 'sources')
    _names(harvest_sources, 'harvest_sources', allow_empty=True)
    _require(set(harvest_sources) <= set(sources),
             'harvest_sourcesはsourcesの部分集合である必要があります')
    _names(state_keys, 'state_keys')

    indexed = _index_episodes(episodes, sources)
    rows = _index_sidecar(sidecar_rows, indexed, sources, harvest_sources,
                          state_keys)

    by_source = {}
    for source in sources:
        matched = [r for r in rows.values() if r['source'] == source]
        by_source[source] = {
            'episodes': len(matched),
            'frames': sum(r['frame_count'] for r in matched),
            'handover_rows': sum(r['handover_state'] is not None
                                 for r in matched),
            'replay_env_steps': sorted({r['replay_env_step']
                                        for r in matched}),
        }
    return {
        'schema_version': 1,
        'episodes': len(indexed),
        'frames': sum(e['frame_count'] for e in indexed.values()),
        # rows は入力順を保つため、キー列の比較がそのまま行順の比較になる
        'sidecar_order_matches': list(rows) == list(indexed),
        'by_source': by_source,
    }
