"""盤面集合の初期位置から指定置き場までの距離の生観測を集計する。

盤面ごとの検証と距離計算は単一盤面の観測に任せ、ここでは結果を
束ねるだけとする。合否、完了、登録可否、適格性は判定しない。

距離条件の閾値、不等号の向き、水平か3次元か、使用軸、丸め規則、
盤面数、指示数、色配分、種、層、抽選、保存形式は未固定とする。
"""

from collections.abc import Iterator

from .board_adoption import _require_text
from .board_initial_zone_distances import observe_board_initial_zone_distances
from .board_instructions import _sequence
from .exclusion_manifest import _coordinate_key, _require

SCHEMA_VERSION = 1


def _summary(entries):
    distances = sorted(row['distance_m'] for _, row in entries)
    return {
        'instruction_count': len(distances),
        'sorted_distance_m': distances,
        'min_distance_m': distances[0] if distances else None,
        'max_distance_m': distances[-1] if distances else None,
    }


def _identifiers(entries, distance):
    return [
        {'group_id': group_id, 'instruction_id': row['instruction_id']}
        for group_id, row in entries if row['distance_m'] == distance
    ]


def report_board_set_distances(
        board_inputs, *, expected_group_ids, expected_count,
        allowed_combinations, forbidden_combinations,
        allowed_template_ids, forbidden_template_ids, axes, metric):
    """全盤面を観測し、期待盤面順で集合の生観測を返す。

    引数はすべて明示し、既定値は設けない。expected_count は盤面あたりの
    指示数。期待盤面 ID の列は空にできない。盤面が 0 件では、
    単一盤面の観測による設定・軸・距離種別の検証が実行されないため。

    指示 ID の一意性は盤面内だけで要求し、盤面間の重複は許す。
    未固定の採番規則を先取りしないためで、集計行は group_id と
    instruction_id の組で示す。最小・最大・距離ゼロの一覧は
    期待盤面順、盤面内は割当順。

    colors と zone_colors は許可組み合わせの申告順で、出現しない色も
    0件として残し、その最小・最大は None とする。

    declared_centers は同じ置き場色に申告された中心を値ごとに分け、
    期待盤面順の初出順に並べる。比較は単一盤面の観測が返す浮動小数の
    完全一致で、丸めや許容差は使わない。盤面間で中心が食い違っても
    拒否しない。

    duplicate_position_groups は block_pos の座標キー（小数9桁丸め）が
    一致する盤面が2件以上ある組を、期待盤面順の初出順で返す。
    近傍判定ではない。該当しても拒否せず、予約や除外は別工程とする。

    入力の真正性、中心と実環境や解決済み定義との一致、盤面の抽選・層・
    予約・除外・教師・採否は検証しない。選択軸で距離がゼロでも、
    位置全体が一致するとは限らない。この結果は TA10 の実確認や
    登録可否を意味しない。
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
    # 反復子だけを列にし、それ以外の型の可否は単一盤面側の検証に任せる。
    if isinstance(axes, Iterator):
        axes = list(axes)

    observed = {}
    for item in _sequence(board_inputs, 'board_inputs'):
        _require(isinstance(item, dict) and item.keys() == {
            'board', 'assignments', 'zone_centers'},
            'board_inputsの要素のキーが一致しません')
        board_report = observe_board_initial_zone_distances(
            item['board'], expected_count=expected_count,
            assignments=item['assignments'],
            zone_centers=item['zone_centers'],
            axes=axes, metric=metric, **settings)
        group_id = board_report['group_id']
        _require(group_id not in observed, '盤面のgroup_idに重複があります')
        observed[group_id] = board_report
    _require(observed.keys() == expected_ids,
             '盤面のgroup_idがexpected_group_idsと一致しません')

    boards = [observed[group_id] for group_id in group_ids]
    entries = [
        (board['group_id'], row) for board in boards for row in board['rows']
    ]
    combinations = [tuple(pair) for pair in settings['allowed_combinations']]

    colors = []
    for color in dict.fromkeys(color for color, _ in combinations):
        members = {b['group_id'] for b in boards if b['color'] == color}
        colors.append({
            'color': color,
            'board_count': len(members),
            **_summary([e for e in entries if e[0] in members]),
        })

    zone_colors = []
    for zone_color in dict.fromkeys(zone for _, zone in combinations):
        selected = [e for e in entries if e[1]['zone_color'] == zone_color]
        centers = {}
        for group_id, row in selected:
            centers.setdefault(tuple(row['zone_center']), []).append(group_id)
        zone_colors.append({
            'zone_color': zone_color,
            **_summary(selected),
            'declared_centers': [
                {'zone_center': list(center), 'group_ids': groups}
                for center, groups in centers.items()
            ],
        })

    positions = {}
    for board in boards:
        key = _coordinate_key(board['block_pos'], 'block_pos')
        positions.setdefault(key, []).append(board['group_id'])

    overall = _summary(entries)
    return {
        'schema_version': SCHEMA_VERSION,
        'axes': list(boards[0]['axes']),
        'metric': boards[0]['metric'],
        'board_count': len(boards),
        **overall,
        'boards': boards,
        'min_instructions': _identifiers(entries, overall['min_distance_m']),
        'max_instructions': _identifiers(entries, overall['max_distance_m']),
        'zero_distance_instructions': _identifiers(entries, 0.0),
        'colors': colors,
        'zone_colors': zone_colors,
        'duplicate_position_groups': [
            # -0.0 は 0.0 として出力する。
            {'position_key': [value + 0.0 for value in key],
             'group_ids': groups}
            for key, groups in positions.items() if len(groups) > 1
        ],
    }
