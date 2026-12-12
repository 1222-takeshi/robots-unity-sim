"""候補位置から生の平面半径と方位角を観測する。

層枠と候補は既存検証を必ず通し、申告された色・半径・前後の
文字列はそのまま残して、指定された原点と平面に対する生の半径と
方位角だけを層・役割ごとに返す。旧配置境界も新しい境界もコードに
置かず、座標からの再分類、申告層との一致判定、適格・不適格や
合否は返さない。位置の同一性判定用の丸めは計算に使わず、元の
座標値で測る。角度の平均は返さず、平面内で原点と一致する場合は
半径0・角度 None とする（平面外の成分は delta_m に残す）。

入力の真正性、実際の抽選、除外・予約、教師結果は検証しない。
申告層の正しさは判定せず、有効空間の広さは測らない。原点と平面が
実環境と一致するかは検証せず、TA10 の実確認が済んだことや
登録可否を意味しない。
"""

import math

from .exclusion_manifest import _coordinate_key, _require
from .stratum_candidates import validate_stratum_candidates


SCHEMA_VERSION = 1


def _normalized_floats(values):
    return [float(value) or 0.0 for value in values]


def _observe_row(candidate, origin_m, plane_axes):
    block_pos = _normalized_floats(candidate['block_pos'])
    delta = _normalized_floats(
        position - origin for position, origin in zip(block_pos, origin_m)
    )
    _require(all(math.isfinite(value) for value in delta),
             'delta_m が有限ではありません')
    x, y = (delta[axis] for axis in plane_axes)
    radius = math.hypot(x, y)
    _require(math.isfinite(radius), 'plane_radius_m が有限ではありません')

    # 平面上の変位がなければ、平面外の変位にかかわらず方位角は未定義。
    azimuth_rad = azimuth_deg = absolute_rad = absolute_deg = None
    if x != 0.0 or y != 0.0:
        azimuth_rad = math.atan2(y, x)
        azimuth_deg = math.degrees(azimuth_rad)
        absolute_rad = abs(azimuth_rad)
        absolute_deg = abs(azimuth_deg)

    return {
        **candidate,
        'block_pos': block_pos,
        'delta_m': delta,
        'plane_radius_m': radius,
        'azimuth_rad': azimuth_rad,
        'azimuth_deg': azimuth_deg,
        'absolute_azimuth_rad': absolute_rad,
        'absolute_azimuth_deg': absolute_deg,
    }


def _observe_cell(role, candidates, origin_m, plane_axes):
    rows = [
        _observe_row(candidate, origin_m, plane_axes)
        for candidate in candidates
    ]
    radii = sorted(row['plane_radius_m'] for row in rows)
    min_radius = radii[0] if radii else None
    max_radius = radii[-1] if radii else None
    defined = [row for row in rows if row['azimuth_rad'] is not None]
    return {
        'role': role,
        'candidate_count': len(rows),
        'rows': rows,
        'sorted_plane_radius_m': radii,
        'min_plane_radius_m': min_radius,
        'max_plane_radius_m': max_radius,
        'min_candidate_ids': [
            row['candidate_id'] for row in rows
            if row['plane_radius_m'] == min_radius
        ],
        'max_candidate_ids': [
            row['candidate_id'] for row in rows
            if row['plane_radius_m'] == max_radius
        ],
        'sorted_azimuth_rad': sorted(row['azimuth_rad'] for row in defined),
        'sorted_azimuth_deg': sorted(row['azimuth_deg'] for row in defined),
        'undefined_azimuth_candidate_ids': [
            row['candidate_id'] for row in rows if row['azimuth_rad'] is None
        ],
    }


def observe_candidate_geometry(frames, candidates, *,
                               origin_m, plane_axes, metric):
    """候補を検証し、申告層と役割ごとに平面半径と方位角を返す。

    引数はすべて明示し、既定値は設けない。plane_axes は順序つきの
    2軸で、方位角は atan2(delta[plane_axes[1]], delta[plane_axes[0]])
    とし、軸順をソートしない。原点・平面の正式値、半径・前後の
    境界と不等号、新しい層定義や枠数、距離条件、許容偏りは
    ここでは決めない。候補0件の層・役割も落とさず、通常と予備は
    検証済みの抽選順のまま混ぜずに返す。
    """
    strata = validate_stratum_candidates(frames, candidates)
    _coordinate_key(origin_m, 'origin_m')
    origin = _normalized_floats(origin_m)
    _require(
        isinstance(plane_axes, (list, tuple))
        and len(plane_axes) == 2
        and all(type(axis) is int and axis in (0, 1, 2) for axis in plane_axes)
        and plane_axes[0] != plane_axes[1],
        'plane_axes は 0、1、2 のうち異なる二つの軸を指定してください',
    )
    axes = list(plane_axes)
    _require(isinstance(metric, str) and metric == 'euclidean',
             'metric は euclidean のみ対応します')

    return {
        'schema_version': SCHEMA_VERSION,
        'origin_m': origin,
        'plane_axes': axes,
        'metric': 'euclidean',
        'strata': [
            {
                **stratum,
                'primary': _observe_cell(
                    'primary', stratum['primary'], origin, axes,
                ),
                'reserve': _observe_cell(
                    'reserve', stratum['reserve'], origin, axes,
                ),
            }
            for stratum in strata
        ],
    }
