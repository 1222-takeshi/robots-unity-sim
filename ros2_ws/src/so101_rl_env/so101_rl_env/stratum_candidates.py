"""層枠表と、通常・予備候補の固定順を検証する。"""

from collections.abc import Set

from .board_adoption import _as_list, _require_text
from .exclusion_manifest import _coordinate_key, _require

_STRATUM_KEYS = ('color', 'radius', 'direction')
_FRAME_KEYS = {*_STRATUM_KEYS, 'slots', 'reserve_limit'}
_CANDIDATE_KEYS = {
    *_STRATUM_KEYS, 'run_id', 'purpose', 'seed', 'draw_order', 'role',
    'candidate_id', 'group_id', 'block_pos',
}
_ROLES = ('primary', 'reserve')


def _sequence(value, label):
    _require(not isinstance(value, Set),
             f'{label}には重複を検出できる列が必要です')
    return _as_list(value, label)


def _stratum(row, label):
    for key in _STRATUM_KEYS:
        _require_text(row[key], f'{label}の{key}')
    return tuple(row[key] for key in _STRATUM_KEYS)


def _count(value, label):
    _require(type(value) is int and value >= 0,
             f'{label}には0以上の整数が必要です')


def validate_stratum_candidates(frames, candidates):
    """層ごとに固定順の通常・予備候補と不足数を返す。

    層の集合（色・半径・前後の具体値）、枠数、端数配分を含む
    層枠表、層ごとの予備上限、種はすべて呼び出し側が明示し、
    暗黙の既定値は持たない。層の重複、枠表にない層の候補、
    候補 ID・盤面 ID（group_id）・位置キーの重複、枠を超える
    通常候補、上限を超える予備、run ID・用途が混ざった候補列、
    未知キー・型不正は ValueError。候補は自分の層にだけ属し、
    他層への振り替えは行わない。固定順は抽選順の昇順とし、
    欠番は許すが、層・通常/予備の中での抽選順の重複は拒否する
    （層間・役割間の採番方法は固定しない）。種は候補ごとに
    記録し、補充で種が進む経路もあり得るため一致を要求しない。

    不足は埋めず、採否・除外前の登録件数ベースで返す。
    primary_shortage は枠数から通常候補数を
    引いた数、shortage_after_reserves は同層の予備をすべて使って
    も残る不足数で、予備の繰り上げ自体は行わない。位置の同一性
    には既存の小数9桁丸めキーを使い、近傍判定はしない。

    保証するのは入力した枠表と候補記録の整合性のみで、抽選その
    もの、種・抽選順の真正性、座標から半径・前後への再分類
    （境界は未確定）、除外・位置予約、教師実行、採否・棄却記録は
    検証しない。
    """
    table = {}
    for frame in _sequence(frames, 'frames'):
        _require(isinstance(frame, dict) and frame.keys() == _FRAME_KEYS,
                 '層枠のキーが一致しません')
        stratum = _stratum(frame, '層枠')
        _count(frame['slots'], 'slots')
        _count(frame['reserve_limit'], 'reserve_limit')
        _require(stratum not in table, '層枠表に層の重複があります')
        table[stratum] = (frame, {role: [] for role in _ROLES})
    _require(bool(table), 'framesには1件以上が必要です')

    run = None
    seen = {key: set() for key in
            ('candidate_id', 'group_id', 'draw_order', 'position')}
    for row in _sequence(candidates, 'candidates'):
        _require(isinstance(row, dict) and row.keys() == _CANDIDATE_KEYS,
                 '候補のキーが一致しません')
        for key in ('run_id', 'purpose', 'candidate_id', 'group_id'):
            _require_text(row[key], key)
        _require(type(row['seed']) is int, 'seedには整数が必要です')
        _count(row['draw_order'], 'draw_order')
        _require(type(row['role']) is str and row['role'] in _ROLES,
                 'roleにはprimaryまたはreserveが必要です')
        stratum = _stratum(row, '候補')
        _require(stratum in table, '層枠表にない層の候補があります')
        if run is None:
            run = (row['run_id'], row['purpose'])
        _require((row['run_id'], row['purpose']) == run,
                 'run ID・用途が混ざっています')
        values = {
            'candidate_id': row['candidate_id'],
            'group_id': row['group_id'],
            'draw_order': (stratum, row['role'], row['draw_order']),
            'position': _coordinate_key(row['block_pos'], 'block_pos'),
        }
        for key, value in values.items():
            _require(value not in seen[key], f'候補の{key}に重複があります')
            seen[key].add(value)
        table[stratum][1][row['role']].append(row)

    result = []
    for frame, grouped in table.values():
        ordered = {}
        for role, limit in (('primary', frame['slots']),
                            ('reserve', frame['reserve_limit'])):
            rows = sorted(grouped[role], key=lambda row: row['draw_order'])
            _require(len(rows) <= limit,
                     f'{role}候補が層の上限を超えています')
            ordered[role] = [dict(row, block_pos=list(row['block_pos']))
                             for row in rows]
        shortage = frame['slots'] - len(ordered['primary'])
        result.append({
            **frame, **ordered,
            'primary_shortage': shortage,
            'shortage_after_reserves':
                max(0, shortage - len(ordered['reserve'])),
        })
    return result
