"""盤面集合に申告されたテンプレート割当の生観測を集計する。

設定そのものの正しさ、実際の抽選、位置予約、距離条件、教師実行、
採否は検証しない。指示文生成と漏洩観測は別工程の担当で、
ここでは言語を扱わない。分布は交絡や多様性の良し悪し、技術受入の
実確認、登録可否を意味しない。

テンプレート割当規則、文面配分、許可・禁止の具体値、指示数、盤面数、
言語、種、層化端数、距離条件、指示 ID の採番規則は未固定とする。
"""

from collections import Counter, defaultdict

from .board_adoption import _require_text
from .board_instructions import expand_board_instructions, _sequence
from .exclusion_manifest import _require

SCHEMA_VERSION = 1


def report_board_template_assignments(
        board_inputs, *, expected_group_ids, expected_count,
        allowed_combinations, forbidden_combinations,
        allowed_template_ids, forbidden_template_ids):
    """盤面を展開し、期待盤面順と設定の申告順で観測結果を返す。

    期待盤面 ID の列は空にできない。盤面が 0 件では、指示展開の
    入口による設定検証が実行されないため。
    """
    group_ids = _sequence(expected_group_ids, 'expected_group_ids')
    _require(bool(group_ids), 'expected_group_idsには1件以上が必要です')
    for group_id in group_ids:
        _require(type(group_id) is str,
                 'expected_group_idsの要素にはstrが必要です')
        _require_text(group_id, 'expected_group_idsの要素')
    expected_ids = set(group_ids)
    _require(len(expected_ids) == len(group_ids),
             'expected_group_idsに重複があります')

    settings = {
        name: _sequence(value, name)
        for name, value in (
            ('allowed_combinations', allowed_combinations),
            ('forbidden_combinations', forbidden_combinations),
            ('allowed_template_ids', allowed_template_ids),
            ('forbidden_template_ids', forbidden_template_ids),
        )
    }
    expanded = {}
    for item in _sequence(board_inputs, 'board_inputs'):
        _require(isinstance(item, dict)
                 and item.keys() == {'board', 'assignments'},
                 'board_inputsの要素のキーが一致しません')
        rows = expand_board_instructions(
            item['board'], expected_count=expected_count,
            assignments=item['assignments'], **settings)
        group_id = rows[0]['group_id']
        _require(group_id not in expanded, '盤面のgroup_idに重複があります')
        expanded[group_id] = rows
    _require(expanded.keys() == expected_ids,
             '盤面のgroup_idがexpected_group_idsと一致しません')

    combinations = [tuple(pair) for pair in settings['allowed_combinations']]
    colors = dict.fromkeys(color for color, _ in combinations)
    zone_colors = dict.fromkeys(zone_color for _, zone_color in combinations)
    boards = []
    distribution = defaultdict(list)
    instruction_groups = defaultdict(list)
    template_groups = defaultdict(list)
    color_boards = Counter()
    color_instructions = Counter()
    by_color = Counter()
    by_zone = Counter()
    by_combination = Counter()

    for group_id in group_ids:
        rows = expanded[group_id]
        color = rows[0]['color']
        template_ids = [row['template_id'] for row in rows]
        counts = Counter(template_ids)
        boards.append({
            'group_id': group_id,
            'color': color,
            'instructions': rows,
            'template_ids': template_ids,
            'distinct_template_count': len(counts),
            'max_template_instruction_count': max(counts.values()),
            'template_instruction_counts': [
                {'template_id': template_id, 'instruction_count': count}
                for template_id, count in counts.items()
            ],
        })
        distribution[len(counts)].append(group_id)
        color_boards[color] += 1
        color_instructions[color] += len(rows)
        for template_id in counts:
            template_groups[template_id].append(group_id)
        for row in rows:
            template_id, zone_color = row['template_id'], row['zone_color']
            instruction_groups[row['instruction_id']].append(group_id)
            by_color[template_id, color] += 1
            by_zone[template_id, zone_color] += 1
            by_combination[template_id, color, zone_color] += 1

    templates = []
    for template_id in settings['allowed_template_ids']:
        groups = template_groups[template_id]
        templates.append({
            'template_id': template_id,
            'instruction_count': sum(by_color[template_id, c] for c in colors),
            'board_count': len(groups),
            'group_ids': groups,
            'by_color': [
                {'color': color,
                 'instruction_count': by_color[template_id, color]}
                for color in colors
            ],
            'by_zone_color': [
                {'zone_color': zone,
                 'instruction_count': by_zone[template_id, zone]}
                for zone in zone_colors
            ],
            'by_combination': [
                {'color': color, 'zone_color': zone,
                 'instruction_count': by_combination[template_id, color, zone]}
                for color, zone in combinations
            ],
        })

    return {
        'schema_version': SCHEMA_VERSION,
        'board_count': len(boards),
        'instruction_count': sum(color_instructions.values()),
        'boards': boards,
        'templates': templates,
        'distinct_template_count_distribution': [
            {'value': value, 'count': len(groups), 'group_ids': groups}
            for value, groups in sorted(distribution.items())
        ],
        'colors': [
            {'color': color, 'board_count': color_boards[color],
             'instruction_count': color_instructions[color]}
            for color in colors
        ],
        'reused_instruction_ids': [
            {'instruction_id': instruction_id, 'group_ids': groups}
            for instruction_id, groups in instruction_groups.items()
            if len(groups) > 1
        ],
    }
