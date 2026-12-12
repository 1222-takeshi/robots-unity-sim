"""最終照合済みのファイルから、明示した位置集合の最近傍距離を求める。"""

from collections import defaultdict
import hashlib

from . import position_reservations
from .exclusion_manifest import _coordinate_key, _require
from .final_position_check import _manifest, _read, verify_final_positions
from .nearest_position_distances import nearest_distance_report


def _checked_selection(selection, name):
    """選択を一度だけタプルへ写し、検査した写しそのものを返す。"""
    message = f'{name} は空でない文字列の重複のないリストかタプルが必要です'
    _require(isinstance(selection, (list, tuple)), message)
    snapshot = tuple(selection)
    _require(all(type(value) is str and value for value in snapshot)
             and len(set(snapshot)) == len(snapshot), message)
    return snapshot


def _verified_bytes(path, name, fingerprints):
    content = _read(path, name)
    _require(hashlib.sha256(content).hexdigest() == fingerprints[name],
             f'{name}: 最終照合後に指紋が変わりました')
    return content


def _components(selection, rows_by_name, field, union):
    components = []
    for name in selection:
        _require(name in rows_by_name, f'{field}: 未知の選択です: {name!r}')
        rows = rows_by_name[name]
        keys = set(rows)
        union.update(keys)
        components.append({field: name, 'rows': len(rows),
                           'positions': len(keys)})
    return components


def _side(label, source_ids, purposes, rows_by_source, rows_by_purpose):
    union = set()
    sources = _components(source_ids, rows_by_source, 'source_id', union)
    reservations = _components(purposes, rows_by_purpose, 'purpose', union)
    _require(union, f'{label}: 選択した集合に位置がありません')
    return {'label': label, 'sources': sources,
            'reservation_purposes': reservations, 'positions': len(union),
            # 最近傍報告と同じく -0.0 を 0.0 へそろえ、両者の表記を一致させる。
            'position_keys': [[v + 0.0 for v in key]
                              for key in sorted(union)]}


def verified_nearest_position_report(
        manifest_path, reservations_path, *, source_paths,
        discarded_source_id, disjoint_source_pairs, expected_counts,
        query_label, reference_label, query_source_ids,
        query_reservation_purposes, reference_source_ids,
        reference_reservation_purposes, axes, metric):
    """照合した位置のうち、選択した成分の和集合を一意な位置単位で測る。

    未選択の成分は集計から除く。集合の意味や、選択が評価・学習の
    全体を網羅するかは照合しない。近傍規約と閾値、正式な軸（水平か
    3 次元か）、予約の対象範囲、正式な出典名・用途名・件数は未固定。
    ファイルと指紋の整合を超える真正性は証明しない。TA11 の受入や
    登録可否の判定には用いない。
    """
    # 以降は写しだけを使い、照合中に呼び出し側が変えても影響を受けない。
    query_source_ids = _checked_selection(
        query_source_ids, 'query_source_ids')
    query_reservation_purposes = _checked_selection(
        query_reservation_purposes, 'query_reservation_purposes')
    reference_source_ids = _checked_selection(
        reference_source_ids, 'reference_source_ids')
    reference_reservation_purposes = _checked_selection(
        reference_reservation_purposes, 'reference_reservation_purposes')
    _require((query_source_ids or query_reservation_purposes)
             and (reference_source_ids or reference_reservation_purposes),
             '両側で少なくとも一つの出典または予約用途を選んでください')
    _require(not set(query_source_ids).intersection(reference_source_ids),
             '同じ出典を両側に選べません')
    _require(not set(query_reservation_purposes).intersection(
        reference_reservation_purposes), '同じ予約用途を両側に選べません')

    final_check = verify_final_positions(
        manifest_path, reservations_path, source_paths=source_paths,
        discarded_source_id=discarded_source_id,
        disjoint_source_pairs=disjoint_source_pairs,
        expected_counts=expected_counts)
    fingerprints = final_check['sha256']
    manifest = _verified_bytes(manifest_path, 'manifest', fingerprints)
    reservations = _verified_bytes(
        reservations_path, 'reservations', fingerprints)

    _, rows_by_source, _ = _manifest(manifest)
    source_keys = {source_id: list(keys.values())
                   for source_id, keys in rows_by_source.items()}
    rows_by_purpose = defaultdict(list)
    rows, _ = position_reservations._parse(reservations)
    for row in rows.values():
        rows_by_purpose[row['purpose']].append(
            _coordinate_key(row['block_pos'], '予約台帳'))

    query = _side(query_label, query_source_ids, query_reservation_purposes,
                  source_keys, rows_by_purpose)
    reference = _side(reference_label, reference_source_ids,
                      reference_reservation_purposes, source_keys,
                      rows_by_purpose)
    nearest = nearest_distance_report(
        query['position_keys'], reference['position_keys'],
        query_label=query_label, reference_label=reference_label,
        axes=axes, metric=metric)
    return {'schema_version': 1, 'final_check': final_check, 'query': query,
            'reference': reference, 'nearest': nearest}
