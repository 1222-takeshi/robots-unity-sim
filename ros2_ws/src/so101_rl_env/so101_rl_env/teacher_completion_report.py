"""教師の完遂・脱落を、合否を付けずに合成記録から集計する。

回復採取の集計は分類済みタスクの区間内件数、盤面監査は採否記録の
全体件数、層別報告は候補順と層別棄却内訳をそれぞれ担う。ここで
足すのは技術受入の観測層だけである。区間×配置区分の教師完遂率、
対象色×配置区分の全指示成功盤面率、理由コード別脱落を、最初の
行動・付着・グリッパ・掴みずれ・lift・置き場距離・解放・所要の
生観測を残したまま数える。

区間・配置・対象色・理由コードの集合と盤面あたり指示数はすべて
既定なしの明示引数で、確認数・完遂率下限・閾値・不足対処は持た
ない。生観測の単位は解釈せず、観測から完遂を推定もしない。率の
分母が0のセルは0件のまま残し、率は None とする（0.0と混ぜない）。
構造の不正だけを ValueError とし、脱落そのものは観測として返す。
入力の真正性、教師実行、状態や画像の実体は検証しない。
"""

import math

from .board_adoption import _require_text
from .board_instructions import _sequence
from .exclusion_manifest import _require

SCHEMA_VERSION = 1
_OBSERVATION_KEYS = {
    'first_action', 'attached', 'gripper', 'grasp_offset', 'lift',
    'placement_distance', 'released', 'duration',
}
_ATTEMPT_KEYS = {'attempt_id', 'segment', 'placement', 'completed',
                 'drop_reason_code'} | _OBSERVATION_KEYS
_BOARD_KEYS = {'board_id', 'target_color', 'placement', 'instructions'}
_INSTRUCTION_KEYS = {'instruction_id', 'completed',
                     'drop_reason_code'} | _OBSERVATION_KEYS


def _texts(value, label, *, allow_empty=False):
    rows = _sequence(value, label)
    _require(allow_empty or bool(rows), f'{label}には1件以上が必要です')
    for row in rows:
        _require(type(row) is str, f'{label}の要素には文字列が必要です')
        _require_text(row, f'{label}の要素')
    _require(len(set(rows)) == len(rows), f'{label}に重複があります')
    return rows


def _identifier(value, label):
    # 非ハッシュの str サブクラスで重複確認が TypeError にならないよう。
    _require(type(value) is str, f'{label}には文字列が必要です')
    _require_text(value, label)


def _finite(value, label, *, nonnegative=False, optional=False):
    if optional and value is None:
        return
    # 巨大な int を float 変換で溢れさせない。bool は型が違うので落ちる。
    _require(type(value) is int
             or (type(value) is float and math.isfinite(value)),
             f'{label}には有限の数値が必要です')
    _require(not nonnegative or value >= 0,
             f'{label}には0以上の数値が必要です')


def _outcome(row, reasons):
    """完遂と理由コード、生観測の型を検証し、コピーを返す。"""
    _require(type(row['completed']) is bool,
             'completedは真偽値が必要です')
    if row['completed']:
        _require(row['drop_reason_code'] is None,
                 '完遂した記録に脱落理由があります')
    else:
        _require(type(row['drop_reason_code']) is str
                 and row['drop_reason_code'] in reasons,
                 '脱落理由コードが明示集合にありません')
    _require(not isinstance(row['first_action'], (bytearray, memoryview)),
             'first_actionには数値の列が必要です')
    action = _sequence(row['first_action'], 'first_action')
    _require(bool(action), 'first_actionには1件以上が必要です')
    for value in action:
        _finite(value, 'first_actionの要素')
    for key in ('attached', 'released'):
        _require(type(row[key]) is bool, f'{key}は真偽値が必要です')
    _finite(row['gripper'], 'gripper')
    _finite(row['grasp_offset'], 'grasp_offset',
            nonnegative=True, optional=True)
    _finite(row['lift'], 'lift', optional=True)
    _finite(row['placement_distance'], 'placement_distance',
            nonnegative=True, optional=True)
    _finite(row['duration'], 'duration', nonnegative=True)
    return dict(row, first_action=list(action))


def _rate(numerator, denominator):
    return numerator / denominator if denominator else None


def teacher_completion_report(segment_attempts, boards, *, segments,
                              placements, target_colors,
                              drop_reason_codes, instructions_per_board):
    """明示設定だけに基づき、完遂率・脱落内訳・生観測を返す。

    ``segment_attempts`` は区間側の開始済み試行、``boards`` は
    ``instructions_per_board`` 件の指示記録を過不足なく持つ盤面で、
    どちらも0件を明示できる。掴みずれ・lift・置き場距離は到達して
    いない試行では None を許す。試行ID・盤面IDの重複、盤面内の
    指示ID重複、設定にない区間・配置・色・理由、未知キー・型不正は
    ValueError。盤面の脱落内訳は指示単位で数え、全指示成功でない
    盤面数とは分ける。セルは設定順に全組み合わせを返す。
    """
    segments = _texts(segments, 'segments')
    placements = _texts(placements, 'placements')
    target_colors = _texts(target_colors, 'target_colors')
    reasons = _texts(drop_reason_codes, 'drop_reason_codes',
                     allow_empty=True)
    _require(type(instructions_per_board) is int
             and instructions_per_board >= 1,
             'instructions_per_boardには1以上の整数が必要です')

    cells = {(segment, placement): {
        'segment': segment, 'placement': placement, 'attempted': 0,
        'completed': 0, 'dropped': 0,
        'dropped_by_reason': {code: 0 for code in reasons}}
        for segment in segments for placement in placements}
    attempts, seen = [], set()
    for row in _sequence(segment_attempts, 'segment_attempts'):
        _require(isinstance(row, dict) and row.keys() == _ATTEMPT_KEYS,
                 '試行記録のキーが一致しません')
        _identifier(row['attempt_id'], 'attempt_id')
        _require(row['attempt_id'] not in seen,
                 'attempt_idに重複があります')
        seen.add(row['attempt_id'])
        _require(type(row['segment']) is str
                 and type(row['placement']) is str
                 and (row['segment'], row['placement']) in cells,
                 '設定にない区間または配置区分があります')
        row = _outcome(row, reasons)
        cell = cells[(row['segment'], row['placement'])]
        cell['attempted'] += 1
        if row['completed']:
            cell['completed'] += 1
        else:
            cell['dropped'] += 1
            cell['dropped_by_reason'][row['drop_reason_code']] += 1
        attempts.append(row)
    for cell in cells.values():
        cell['completion_rate'] = _rate(cell['completed'],
                                        cell['attempted'])

    board_cells = {(color, placement): {
        'target_color': color, 'placement': placement, 'boards': 0,
        'all_completed': 0, 'not_all_completed': 0,
        'dropped_instructions_by_reason': {code: 0 for code in reasons}}
        for color in target_colors for placement in placements}
    kept, seen = [], set()
    for board in _sequence(boards, 'boards'):
        _require(isinstance(board, dict)
                 and board.keys() == _BOARD_KEYS,
                 '盤面記録のキーが一致しません')
        _identifier(board['board_id'], 'board_id')
        _require(board['board_id'] not in seen, 'board_idに重複があります')
        seen.add(board['board_id'])
        _require(type(board['target_color']) is str
                 and type(board['placement']) is str
                 and (board['target_color'],
                      board['placement']) in board_cells,
                 '設定にない対象色または配置区分があります')
        rows = _sequence(board['instructions'], 'instructions')
        _require(len(rows) == instructions_per_board,
                 '盤面あたり指示数が一致しません')
        instructions, ids = [], set()
        for row in rows:
            _require(isinstance(row, dict)
                     and row.keys() == _INSTRUCTION_KEYS,
                     '指示記録のキーが一致しません')
            _identifier(row['instruction_id'], 'instruction_id')
            _require(row['instruction_id'] not in ids,
                     '盤面内のinstruction_idに重複があります')
            ids.add(row['instruction_id'])
            instructions.append(_outcome(row, reasons))
        cell = board_cells[(board['target_color'], board['placement'])]
        cell['boards'] += 1
        cell['all_completed' if all(r['completed'] for r in instructions)
             else 'not_all_completed'] += 1
        for row in instructions:
            if not row['completed']:
                cell['dropped_instructions_by_reason'][
                    row['drop_reason_code']] += 1
        kept.append(dict(board, instructions=instructions))
    for cell in board_cells.values():
        cell['all_completed_rate'] = _rate(cell['all_completed'],
                                           cell['boards'])

    return {
        'schema_version': SCHEMA_VERSION,
        'segment_placement': list(cells.values()),
        'board_color_placement': list(board_cells.values()),
        'observations': {'segment_attempts': attempts, 'boards': kept},
    }
