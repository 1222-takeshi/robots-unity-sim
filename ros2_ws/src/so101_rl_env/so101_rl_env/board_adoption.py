"""同一盤面・複数指示を一括採用できるか検証する。"""

from collections.abc import Mapping, Set

from .exclusion_manifest import _coordinate_key, _require


_ATTEMPT_KEYS = {
    'episode_id', 'group_id', 'instruction_id', 'block_pos', 'success',
}


def _as_list(value, label):
    _require(
        not isinstance(value, (str, bytes, Mapping)),
        f'{label}には項目の反復可能オブジェクトが必要です',
    )
    try:
        iterator = iter(value)
    except TypeError as error:
        raise ValueError(f'{label}は反復可能である必要があります') from error
    return list(iterator)


def _require_text(value, label):
    _require(
        isinstance(value, str) and bool(value.strip()),
        f'{label}には空白だけではない文字列が必要です',
    )


def adopt_board(attempts, *, expected_count, expected_instructions):
    """全件が条件を満たす場合に限り、指定された指示順で行のコピーを返す。

    件数と指示集合は呼び出し側が明示し、暗黙の既定値は持たない。
    不正・不一致・一部失敗は ValueError で、部分採用は返さない。
    位置の同一性には既存の小数9桁丸めキーを使い、近傍判定はしない。
    保証するのは入力行の盤面・指示・位置の整合性と全件成功のみで、
    教師結果の真正性、層化、確保通り・評価専用文面の除外、位置予約、
    棄却記録は検証しない。
    """
    _require(
        type(expected_count) is int
        and expected_count >= 1,
        'expected_countには1以上の整数が必要です',
    )
    _require(not isinstance(expected_instructions, Set),
             'expected_instructions には順序のある列が必要です')
    instructions = _as_list(expected_instructions, 'expected_instructions')
    _require(len(instructions) == expected_count, '期待する指示の件数が一致しません')
    for instruction in instructions:
        _require_text(instruction, 'expected_instructionsの要素')
    expected = set(instructions)
    _require(len(expected) == expected_count, '期待する指示に重複があります')

    rows = _as_list(attempts, 'attempts')
    _require(len(rows) == expected_count, '試行の件数が一致しません')
    by_instruction = {}
    episodes = set()
    groups = set()
    positions = set()

    for row in rows:
        _require(isinstance(row, dict), '試行は辞書である必要があります')
        _require(row.keys() == _ATTEMPT_KEYS, '試行のキーが一致しません')
        for key in ('episode_id', 'group_id', 'instruction_id'):
            _require_text(row[key], key)
        instruction = row['instruction_id']
        episode = row['episode_id']
        position = _coordinate_key(row['block_pos'], 'block_pos')
        _require(isinstance(row['success'], bool), 'successは真偽値が必要です')
        _require(row['success'], '失敗した試行があります')
        _require(instruction not in by_instruction, '試行の指示に重複があります')
        _require(episode not in episodes, 'エピソードに重複があります')
        by_instruction[instruction] = row
        episodes.add(episode)
        groups.add(row['group_id'])
        positions.add(position)

    _require(by_instruction.keys() == expected, '試行の指示集合が一致しません')
    _require(len(groups) == 1, '試行のグループが一致しません')
    _require(len(positions) == 1, '試行の位置が一致しません')
    return [
        dict(
            by_instruction[key],
            block_pos=list(by_instruction[key]['block_pos']),
        )
        for key in instructions
    ]
