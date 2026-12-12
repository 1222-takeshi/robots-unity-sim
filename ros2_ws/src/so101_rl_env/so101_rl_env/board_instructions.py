"""同一盤面への指示割当を検証して展開する。"""

from collections.abc import Set

from .board_adoption import _as_list, _require_text
from .exclusion_manifest import _coordinate_key, _require
from .pickplace import COLORS
from .task_templates import TEMPLATE_IDS


def _sequence(value, label):
    _require(not isinstance(value, Set),
             f'{label}には重複を検出できる列が必要です')
    return _as_list(value, label)


def _known(value, universe):
    # 非ハッシュ値や等価な別型を集合判定へ渡さない。
    return type(value) is str and value in universe


def _unique(items, label):
    result = set()
    for item in items:
        _require(item not in result, f'{label}に重複があります')
        result.add(item)
    return result


def _combinations(value, label):
    combos = []
    for item in _sequence(value, label):
        _require(isinstance(item, (list, tuple)) and len(item) == 2,
                 f'{label}の要素には対象色と置き場色の組が必要です')
        _require(all(_known(color, COLORS) for color in item),
                 f'{label}に未知の色があります')
        combos.append(tuple(item))
    return _unique(combos, label)


def _templates(value, label):
    items = _sequence(value, label)
    for item in items:
        _require(_known(item, TEMPLATE_IDS), f'{label}に未知のテンプレートがあります')
    return _unique(items, label)


def expand_board_instructions(
        board, *, expected_count, allowed_combinations,
        forbidden_combinations, allowed_template_ids,
        forbidden_template_ids, assignments):
    """割当が設定に完全一致する場合に限り、盤面の指示行を順に返す。

    件数、許可・禁止の組み合わせとテンプレート、置き場ごとの割当は
    呼び出し側が明示し、暗黙の既定値は持たない。設定内の重複や
    許可と禁止の重なり、未知の色・テンプレート、禁止または許可外の
    割当、指示 ID・置き場の重複、件数不一致は ValueError。割当は
    盤面の対象色に許可された組み合わせを過不足なく含む必要があり、
    テンプレートの再利用は割当どおりに許す。

    保証するのは入力設定と割当の整合性のみで、設定そのものの正しさ、
    盤面抽選・層化・位置予約、初期位置から置き場までの距離条件、
    指示文の生成、教師実行、棄却記録は検証しない。
    """
    _require(type(expected_count) is int and expected_count >= 1,
             'expected_countには1以上の整数が必要です')
    allowed = _combinations(allowed_combinations, 'allowed_combinations')
    forbidden = _combinations(
        forbidden_combinations, 'forbidden_combinations')
    _require(not allowed & forbidden,
             '許可と禁止の組み合わせが重なっています')
    templates = _templates(allowed_template_ids, 'allowed_template_ids')
    banned = _templates(forbidden_template_ids, 'forbidden_template_ids')
    _require(not templates & banned,
             '許可と禁止のテンプレートが重なっています')
    _require(bool(templates),
             'allowed_template_idsには1件以上が必要です')

    _require(isinstance(board, dict)
             and board.keys() == {'group_id', 'color', 'block_pos'},
             '盤面のキーが一致しません')
    _require_text(board['group_id'], 'group_id')
    _require(_known(board['color'], COLORS), '盤面の対象色が未知です')
    _coordinate_key(board['block_pos'], 'block_pos')
    board_allowed = {combo for combo in allowed
                     if combo[0] == board['color']}
    _require(len(board_allowed) == expected_count,
             '盤面の対象色に許可された組み合わせの件数が一致しません')

    rows = _sequence(assignments, 'assignments')
    _require(len(rows) == expected_count, '割当の件数が一致しません')
    seen_ids, seen_zones, result = set(), set(), []
    for row in rows:
        _require(isinstance(row, dict) and row.keys() == {
            'instruction_id', 'zone_color', 'template_id'},
            '割当のキーが一致しません')
        _require_text(row['instruction_id'], 'instruction_id')
        _require(_known(row['zone_color'], COLORS), '置き場色が未知です')
        combo = (board['color'], row['zone_color'])
        _require(combo not in forbidden, '禁止された組み合わせがあります')
        _require(combo in allowed, '許可されていない組み合わせがあります')
        _require(_known(row['template_id'], TEMPLATE_IDS),
                 'テンプレートが未知です')
        _require(row['template_id'] not in banned,
                 '禁止されたテンプレートがあります')
        _require(row['template_id'] in templates,
                 '許可されていないテンプレートがあります')
        _require(row['instruction_id'] not in seen_ids,
                 '指示 ID に重複があります')
        _require(row['zone_color'] not in seen_zones,
                 '置き場に重複があります')
        seen_ids.add(row['instruction_id'])
        seen_zones.add(row['zone_color'])
        result.append({
            'group_id': board['group_id'],
            'instruction_id': row['instruction_id'],
            'block_pos': list(board['block_pos']),
            'color': board['color'],
            'zone_color': row['zone_color'],
            'template_id': row['template_id'],
        })
    return result
