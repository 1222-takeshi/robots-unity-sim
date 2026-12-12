"""盤面の初期位置から指定置き場までの距離を観測する。"""

from math import hypot, isfinite

from .board_instructions import expand_board_instructions
from .exclusion_manifest import _coordinate_key, _require
from .nearest_position_distances import _axes

SCHEMA_VERSION = 1


def _normalized_floats(values):
    return [float(value) or 0.0 for value in values]


def observe_board_initial_zone_distances(
        board, *, expected_count, allowed_combinations,
        forbidden_combinations, allowed_template_ids,
        forbidden_template_ids, assignments, zone_centers, axes, metric):
    """同一盤面の全指示について初期位置から指定置き場までを観測する。

    引数はすべて明示し、既定値は設けない。正式な使用軸、閾値、
    不等号の向き、丸め規則はここでは決めない。座標の同一性判定用の
    丸めと距離条件の丸めは別なので、計算と出力には元の座標を使う。
    置き場中心は解決済みの対象定義などから呼び出し側が渡す。

    入力の真正性、中心と実環境や解決済み定義との一致、盤面の
    抽選・層・予約・教師は検証しない。選択軸で距離がゼロでも、
    位置全体が一致するとは限らない。
    """
    instructions = expand_board_instructions(
        board,
        expected_count=expected_count,
        allowed_combinations=allowed_combinations,
        forbidden_combinations=forbidden_combinations,
        allowed_template_ids=allowed_template_ids,
        forbidden_template_ids=forbidden_template_ids,
        assignments=assignments,
    )
    axes = _axes(axes)
    _require(isinstance(metric, str) and metric == 'euclidean',
             'metric は euclidean のみ対応します')
    _require(isinstance(zone_centers, dict),
             '置き場中心は辞書が必要です')
    zone_colors = {row['zone_color'] for row in instructions}
    _require(zone_centers.keys() == zone_colors,
             '置き場中心のキーは指示の置き場色と過不足なく一致する必要があります')

    first = instructions[0]
    block_pos = _normalized_floats(first['block_pos'])
    rows = []
    for instruction in instructions:
        zone_color = instruction['zone_color']
        center = zone_centers[zone_color]
        _coordinate_key(center, f'置き場中心（{zone_color}）')
        zone_center = _normalized_floats(center)
        delta = [
            target - start for target, start in zip(zone_center, block_pos)
        ]
        _require(all(isfinite(value) for value in delta),
                 f'座標差が有限ではありません（{zone_color}）')
        distance = hypot(*(delta[axis] for axis in axes))
        _require(isfinite(distance),
                 f'距離が有限ではありません（{zone_color}）')
        rows.append({
            'instruction_id': instruction['instruction_id'],
            'zone_color': zone_color,
            'template_id': instruction['template_id'],
            'zone_center': zone_center,
            'delta_m': delta,
            'distance_m': distance,
        })

    minimum = min(row['distance_m'] for row in rows)
    maximum = max(row['distance_m'] for row in rows)
    return {
        'schema_version': SCHEMA_VERSION,
        'group_id': first['group_id'],
        'color': first['color'],
        'block_pos': block_pos,
        'axes': list(axes),
        'metric': metric,
        'rows': rows,
        'min_distance_m': minimum,
        'max_distance_m': maximum,
        'min_instruction_ids': [
            row['instruction_id'] for row in rows
            if row['distance_m'] == minimum
        ],
        'max_instruction_ids': [
            row['instruction_id'] for row in rows
            if row['distance_m'] == maximum
        ],
        'zero_distance_instruction_ids': [
            row['instruction_id'] for row in rows if row['distance_m'] == 0.0
        ],
    }
