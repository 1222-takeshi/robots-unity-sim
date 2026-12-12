"""2 つの位置集合の最近傍距離を、合否を付けずに記述統計として出す。

設計（VLA-6 道具立て TA11・R11）は、新評価集と全学習位置の最近傍
距離分布の出力を求める一方、近傍規約を課すか・水平か 3 次元かは
登録時固定とする。そこで対象集合・使う軸・計量に既定値を置かず、
すべて呼び出し側の明示とし、閾値・合否・分位点はここで決めない。
代わりに行単位の生の距離とソート済み距離を返し、読み取り側が
登録済みの規約で判断できるようにする。

位置は既存の小数 9 桁丸めキーへそろえてから測るので、位置の同一性
（除外・予約・最終照合）と距離の土台が一致する。問い合わせ側の
重複行は落とさず行単位で残し、行数と一意な位置数を併記する。
参照側の重複は最近傍を変えないため計算では一意化し、件数は併記する。
計算量は行数と参照位置数の積で、数千件規模を想定する。返すのは
辞書だけで、ファイル入出力は呼び出し側が既存の厳密 JSON 経路で行う。
両集合は丸め済みキー列の SHA-256 も併記し、自由文字列のラベルだけに
来歴を頼らない。
"""

import hashlib
import json
import math

from .exclusion_manifest import _coordinate_key, _require

SCHEMA_VERSION = 1


def _label(value, name):
    _require(isinstance(value, str) and value.strip(),
             f'{name} は空でない文字列が必要です')
    return value


def _axes(value):
    _require(isinstance(value, (list, tuple)) and value
             and all(type(a) is int and a in (0, 1, 2) for a in value)
             and len(set(value)) == len(value),
             'axes は 0・1・2 の重複しない空でない列が必要です')
    return tuple(sorted(value))


def _keys(positions, label):
    _require(isinstance(positions, list) and positions,
             f'{label}: 位置の空でないリストが必要です')
    # -0.0 を 0.0 へそろえ、代表値や指紋が入力の符号で揺れないようにする。
    return [tuple(v + 0.0 for v in _coordinate_key(p, f'{label}[{i}]'))
            for i, p in enumerate(positions)]


def _digest(keys):
    """入力順の丸め済みキー列を、空白なし JSON の SHA-256 で表す。"""
    content = json.dumps([list(k) for k in keys], allow_nan=False,
                         separators=(',', ':')).encode()
    return hashlib.sha256(content).hexdigest()


def nearest_distance_report(query_positions, reference_positions, *,
                            query_label, reference_label, axes, metric):
    """問い合わせ各行から参照集合への最近傍距離の記述統計を返す。

    axes は距離に使う成分（例: 水平なら (0, 1)、3 次元なら
    (0, 1, 2)）で、どちらを使うかはここでは決めない。metric は
    現状 'euclidean' のみ受け付け、暗黙の計量にしないため必須とする。
    距離 0 の行数と、軸によらず 3 成分キーが参照と一致する行数を
    分けて出す（軸を絞ると距離 0 でも同一位置とは限らない）。
    rows は問い合わせの入力順で、平均・ソート済み距離も重複込みの
    行単位。同距離の代表は位置キーの辞書順で先のものとし、同距離の
    参照位置数と同一キーかどうかを行ごとに残す。最近傍でない参照と
    の距離でも有限でなければ ValueError。閾値との比較や合否は含まない。
    """
    query_label = _label(query_label, 'query_label')
    reference_label = _label(reference_label, 'reference_label')
    axes = _axes(axes)
    _require(metric == 'euclidean',
             f'metric は euclidean のみ対応します: {metric!r}')
    queries = _keys(query_positions, query_label)
    references = _keys(reference_positions, reference_label)
    unique_references = sorted(set(references))

    reference_keys = set(unique_references)
    rows = []
    for query in queries:
        candidates = []
        for reference in unique_references:
            distance = math.hypot(
                *(query[a] - reference[a] for a in axes))
            _require(math.isfinite(distance),
                     f'{query_label}: 距離が有限ではありません: {query}')
            candidates.append((distance, reference))
        # 同距離では位置キーの辞書順で先のものを選び、入力順に依存させない。
        distance, nearest = min(candidates)
        rows.append({
            'position': list(query), 'distance': distance,
            'nearest_reference': list(nearest),
            'tied_reference_positions':
                sum(d == distance for d, _ in candidates),
            'identical_key': query in reference_keys})
    distances = [row['distance'] for row in rows]
    return {
        'schema_version': SCHEMA_VERSION,
        'query_label': query_label,
        'reference_label': reference_label,
        'axes': list(axes),
        'metric': metric,
        'coordinates': 'position_key',
        'query_sha256': _digest(queries),
        'reference_sha256': _digest(references),
        'query_rows': len(queries),
        'query_positions': len(set(queries)),
        'reference_rows': len(references),
        'reference_positions': len(unique_references),
        'zero_distance_rows': sum(d == 0.0 for d in distances),
        'identical_key_rows': sum(q in reference_keys for q in queries),
        'min_distance': min(distances),
        'max_distance': max(distances),
        # 先に割ってから足し、有限な距離同士の総和の溢れを避ける。
        'mean_distance': math.fsum(
            d / len(distances) for d in distances),
        'sorted_distances': sorted(distances),
        'rows': rows,
    }
