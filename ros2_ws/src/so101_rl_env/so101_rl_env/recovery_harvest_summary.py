"""分類済み回復タスクの一意性を検証し、区間枠と脱落を集計する。"""

from collections.abc import Set

from .board_adoption import _as_list, _require_text
from .exclusion_manifest import _require

_FRAME_KEYS = {'segment', 'slots', 'subtypes'}
_PAIR_KEYS = {'target_color', 'zone_color'}
_RECORD_KEYS = {
    'task_id', 'segment', 'subtype', 'target_color', 'zone_color',
    'placement', 'harvest_step', 'disposition', 'drop_reason',
    'episode_id',
}


def _sequence(value, label):
    _require(not isinstance(value, Set),
             f'{label}には重複を検出できる列が必要です')
    return _as_list(value, label)


def _texts(value, label):
    rows = _sequence(value, label)
    _require(bool(rows), f'{label}には1件以上が必要です')
    for row in rows:
        _require_text(row, f'{label}の要素')
    _require(len(set(rows)) == len(rows), f'{label}に重複があります')
    return rows


def _cells(keys):
    return {key: {'classified': 0, 'adopted': 0, 'dropped': 0}
            for key in keys}


def summarize_recovery_harvest(frames, color_pairs, placements,
                               drop_reasons, records):
    """明示設定だけに基づき、区間ごとの計数と脱落内訳を返す。

    区間と枠数、区間ごとのサブ種別、対象色と指定色の対、配置区分、
    脱落理由はすべて呼び出し側が明示し、既定値や配分・閾値・分類式・
    採取トリガ式は持たない。入力 records は分類済みタスクのみで、
    task_id の重複を拒否することで、入力内の task_id 単位で
    分類と採取状態
    （harvest_step は高々1つ）を1件だけ許す。採用には採取ステップと
    一意な episode_id が必要で脱落理由は持てず、脱落には明示集合内の
    理由が必要で episode_id は持てない（採取後の脱落も数えるため
    harvest_step は任意）。設定にない区間・サブ種別・色対・配置・
    理由、他区間のサブ種別、枠を超える採用、未知キー・型不正は
    ValueError。不足は他区間から埋めず、ゼロのセルも残して返す。集計は
    区間内の軸別で、サブ種別×色対×配置の組み合わせ別ではない。

    保証するのは入力記録と設定の整合性と計数のみで、分類・採取時点
    の正しさ、成功・未分類タスクの不在、教師結果の真正性、状態や
    画像の実体、候補・予備の補充は検証しない。サブ種別・色・配置へ
    の配分を課すか自然比とするかも決めない。
    """
    pairs = []
    for row in _sequence(color_pairs, 'color_pairs'):
        _require(isinstance(row, dict) and row.keys() == _PAIR_KEYS,
                 '色対のキーが一致しません')
        _require_text(row['target_color'], 'target_color')
        _require_text(row['zone_color'], 'zone_color')
        pairs.append((row['target_color'], row['zone_color']))
    _require(bool(pairs) and len(set(pairs)) == len(pairs),
             'color_pairsには重複のない1件以上が必要です')
    placements = _texts(placements, 'placements')
    reasons = _texts(drop_reasons, 'drop_reasons')

    table, order = {}, []
    for frame in _sequence(frames, 'frames'):
        _require(isinstance(frame, dict) and frame.keys() == _FRAME_KEYS,
                 '区間枠のキーが一致しません')
        _require_text(frame['segment'], 'segment')
        _require(type(frame['slots']) is int and frame['slots'] >= 0,
                 'slotsには0以上の整数が必要です')
        subtypes = _texts(frame['subtypes'], 'subtypes')
        _require(frame['segment'] not in table, '区間枠に区間の重複があります')
        table[frame['segment']] = {
            'segment': frame['segment'], 'slots': frame['slots'],
            'classified': 0, 'harvested': 0, 'adopted': 0, 'dropped': 0,
            'by_subtype': _cells(subtypes), 'by_color_pair': _cells(pairs),
            'by_placement': _cells(placements),
            'dropped_by_reason': {reason: 0 for reason in reasons},
        }
        order.append(frame['segment'])
    _require(bool(order), 'framesには1件以上が必要です')

    tasks, episodes = set(), set()
    for row in _sequence(records, 'records'):
        _require(isinstance(row, dict) and row.keys() == _RECORD_KEYS,
                 '記録のキーが一致しません')
        for key in ('task_id', 'segment', 'subtype', 'target_color',
                    'zone_color', 'placement'):
            _require_text(row[key], key)
        _require(row['task_id'] not in tasks,
                 '同じタスクに複数の分類・採取状態があります')
        tasks.add(row['task_id'])
        _require(row['segment'] in table, '区間枠にない区間の記録があります')
        cell = table[row['segment']]
        pair = (row['target_color'], row['zone_color'])
        _require(row['subtype'] in cell['by_subtype']
                 and pair in cell['by_color_pair']
                 and row['placement'] in cell['by_placement'],
                 'サブ種別・色対・配置が明示設定にありません')
        step = row['harvest_step']
        _require(step is None or (type(step) is int and step >= 0),
                 'harvest_stepには0以上の整数またはNoneが必要です')
        _require(type(row['disposition']) is str,
                 'dispositionには文字列が必要です')
        if row['disposition'] == 'adopted':
            _require(step is not None and row['drop_reason'] is None,
                     '採用には採取ステップが必要で脱落理由は持てません')
            _require_text(row['episode_id'], 'episode_id')
            _require(row['episode_id'] not in episodes,
                     'episode_idが重複しています')
            episodes.add(row['episode_id'])
        elif row['disposition'] == 'dropped':
            _require(type(row['drop_reason']) is str
                     and row['drop_reason'] in cell['dropped_by_reason']
                     and row['episode_id'] is None,
                     '脱落には設定内の理由が必要でepisode_idは持てません')
        else:
            raise ValueError('dispositionにはadoptedまたはdroppedが必要です')
        outcome = row['disposition']
        cell['classified'] += 1
        cell['harvested'] += step is not None
        cell[outcome] += 1
        for group, key in (('by_subtype', row['subtype']),
                           ('by_color_pair', pair),
                           ('by_placement', row['placement'])):
            cell[group][key]['classified'] += 1
            cell[group][key][outcome] += 1
        if outcome == 'dropped':
            cell['dropped_by_reason'][row['drop_reason']] += 1

    result = []
    for segment in order:
        cell = table[segment]
        _require(cell['adopted'] <= cell['slots'],
                 '区間枠を超えて採用されています')
        cell['shortage'] = cell['slots'] - cell['adopted']
        cell['by_color_pair'] = [
            dict(target_color=pair[0], zone_color=pair[1], **counts)
            for pair, counts in cell['by_color_pair'].items()]
        result.append(cell)
    return result
