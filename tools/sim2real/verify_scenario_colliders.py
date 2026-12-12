#!/usr/bin/env python3
"""再構成環境のシナリオ記録を箱コライダーと照合する。

レーザーの既定高さ 0.0836 m は、車輪半径 0.0336 m
（プロファイルの wheel_diameter_m 0.067183 の半分）と
URDF の laser_joint の z 0.05 m の和。
幾何距離はレーザー原点の軌跡から測る。/scan の距離がレーザー原点からの距離であるため。
接触の確認では、車両中心線に対して箱を車幅の半分ずつ四方へ広げる。
"""
import argparse
import hashlib
import json
import math
from pathlib import Path
import sys


META_KEYS = ('robot', 'run_id', 'mode', 'started_at', 'git', 'seed', 'clock_source',
             'hashes', 'profile', 'bag', 'qos_override')
TOPICS = ('/cmd_vel', '/odom', '/imu', '/scan', '/joint_states', '/tf', '/tf_static', '/clock')
EXPECT_INTS = ('scan_count', 'beam_count', 'finite_beam_count', 'boxes_at_laser_height',
               'contact_box_count')
EXPECT_FLOATS = ('min_finite_range_m', 'geometric_min_distance_m', 'path_start_u',
                 'path_start_v', 'path_end_u', 'path_end_v')
LASER_HEIGHT_BASIS = (
    '既定値は車輪半径 0.0336 m（wheel_diameter_m 0.067183 の半分）'
    'と URDF の laser_joint の z 0.05 m の和'
)
CONTACT_BASIS = '経路は車両中心線のため、箱のフットプリントを車幅の半分ずつ四方へ広げる'
LASER_FORWARD_BASIS = (
    '既定値は URDF の laser_joint の origin の x 0.05 m'
    '（DiffDriveVehicleDimensions.laserOffsetRos = (0.05, 0, 0.05)）'
)


def grid_origin(align):
    """Unity 原点に配置される地面上面の中心を (u, v) で返す。"""
    return tuple((low + high) / 2 for low, high in (align['range_u'], align['range_v']))


def environment_scale(environment, align):
    """シーン生成時の倍率を記録から取得し、無ければ地面の長辺から復元する。"""
    if 'scale_factor' in environment:
        scale = environment['scale_factor']
        source = 'environment.scale_factor'
    else:
        source = 'environment.ground_extent_m_param / max(range_u 幅, range_v 幅)'
        width = max(high - low for low, high in (align['range_u'], align['range_v']))
        if not math.isfinite(width) or width <= 0:
            raise ValueError('align の範囲の長辺は正の有限値である必要があります')
        scale = environment['ground_extent_m_param'] / width
    if not math.isfinite(scale) or scale <= 0:
        raise ValueError('scale_factor は正の有限値である必要があります')
    return scale, source


def odom_path(samples, align, scale, laser_forward_m=0.0):
    """記録順の (x, y, yaw) をグリッドの (u, v) に変換する。

    シーン生成では地面上面の中心を Unity 原点に置き、車両を原点から
    回転後の axis_u 方向へ走らせる。最初の odom 姿勢を基準に変位を
    前方と左方に分解する。右手系 odom の左は axis_v = axis_u × up_axis
    と逆向きなので、左への変位は v から引く。
    レーザーの前方オフセットは各サンプルの yaw 方向に加える。
    """
    u0, v0 = grid_origin(align)
    x0, y0, yaw0 = samples[0]
    c, s = math.cos(yaw0), math.sin(yaw0)
    path = []
    for x, y, yaw in samples:
        dx, dy = x - x0, y - y0
        forward, left = dx * c + dy * s, -dx * s + dy * c
        if laser_forward_m:
            delta_yaw = yaw - yaw0
            forward += laser_forward_m * math.cos(delta_yaw)
            left += laser_forward_m * math.sin(delta_yaw)
        path.append((u0 + forward / scale, v0 - left / scale))
    return path


def intersects_rectangle(start, end, rectangle):
    """各軸で線分のパラメータ区間を切り詰め、閉矩形との交差を調べる。"""
    lower, upper = 0.0, 1.0
    for origin, target, (low, high) in zip(start, end, rectangle):
        delta = target - origin
        if delta == 0:
            if not low <= origin <= high:
                return False
            continue
        first, last = sorted(((low - origin) / delta, (high - origin) / delta))
        lower, upper = max(lower, first), min(upper, last)
        if lower > upper:
            return False
    return True


def point_segment_distance(point, start, end):
    """点から線分への射影を端点間に制限して距離を返す。"""
    du, dv = end[0] - start[0], end[1] - start[1]
    u, v = point[0] - start[0], point[1] - start[1]
    length_squared = du * du + dv * dv
    if not length_squared:
        return math.hypot(u, v)
    t = max(0.0, min(1.0, (u * du + v * dv) / length_squared))
    return math.hypot(u - t * du, v - t * dv)


def segment_rectangle_distance(start, end, rectangle):
    """線分と閉矩形の最短距離を返す。矩形は ((u 下端, 上端), (v 下端, 上端))。"""
    if intersects_rectangle(start, end, rectangle):
        return 0.0
    # 交差しない場合、最短距離は線分の端点か矩形の頂点で得られる。
    endpoint_distance = min(
        math.hypot(*(max(low - value, 0, value - high)
                     for value, (low, high) in zip(point, rectangle)))
        for point in (start, end)
    )
    corner_distance = min(point_segment_distance((u, v), start, end)
                          for u in rectangle[0] for v in rectangle[1])
    return min(endpoint_distance, corner_distance)


def collider_metrics(path, boxes, scale, laser_height_m, vehicle_width_m, vehicle_height_m,
                     *, laser_path=None):
    """幾何距離は /scan の距離の基準であるレーザー原点の軌跡から測る。

    laser_path の省略時はオフセット 0 として扱う。接触判定では車両中心線と、
    車幅の半分ずつ膨らませた箱を使う。
    """
    segments = list(zip(path, path[1:])) or [(path[0], path[0])]
    laser_segments = segments
    if laser_path is not None:
        laser_segments = list(zip(laser_path, laser_path[1:])) or [(laser_path[0], laser_path[0])]
    laser_height = laser_height_m / scale
    vehicle_height = vehicle_height_m / scale
    padding = vehicle_width_m / scale / 2
    laser_count = contact_count = 0
    nearest = distance = None
    contact_indices = []
    for index, box in enumerate(boxes):
        u, h, v = box['center']
        du, dh, dv = box['size']
        bottom, top = h - dh / 2, h + dh / 2
        footprint = ((u - du / 2, u + du / 2), (v - dv / 2, v + dv / 2))
        if bottom <= laser_height <= top:
            laser_count += 1
            if distance != 0:
                for start, end in laser_segments:
                    candidate = segment_rectangle_distance(start, end, footprint)
                    if distance is None or candidate < distance:
                        nearest, distance = index, candidate
                    if distance == 0:
                        break
        if bottom <= vehicle_height and top >= 0:
            expanded = tuple((low - padding, high + padding) for low, high in footprint)
            if any(intersects_rectangle(start, end, expanded) for start, end in segments):
                contact_count += 1
                if len(contact_indices) < 20:
                    contact_indices.append(index)
    return {
        'boxes_at_laser_height': laser_count,
        'geometric_min_distance_m': distance * scale if distance is not None else None,
        'nearest_box_index': nearest,
        'contact_box_count': contact_count,
        'contact_box_indices': contact_indices,
    }


def scan_metrics(scans):
    """LaserScan の範囲内にある有限値を数え、最小値を求める。"""
    scan_count = beam_count = finite_count = 0
    minimum = None
    for scan in scans:
        scan_count += 1
        beam_count += len(scan.ranges)
        for value in scan.ranges:
            if math.isfinite(value) and scan.range_min <= value <= scan.range_max:
                finite_count += 1
                if minimum is None or value < minimum:
                    minimum = value
    return {
        'scan_count': scan_count,
        'beam_count': beam_count,
        'finite_beam_count': finite_count,
        'finite_ratio': finite_count / beam_count if beam_count else None,
        'min_finite_range_m': minimum,
    }


def meta_key_presence(meta):
    """記録仕様 §3 の必須キーの有無を返す。null の値も存在として扱う。"""
    return {key: key in meta for key in META_KEYS}


def recording_completeness(meta, scenario_path, bag_dir, topics):
    """記録仕様 §3、§4.1、§4.3 のファイルとトピックを確認する。"""
    return {
        'meta_keys': meta_key_presence(meta),
        'scenario_yaml_present': scenario_path.is_file(),
        'bag_directory_present': bag_dir.is_dir(),
        'bag_metadata_yaml_present': (bag_dir / 'metadata.yaml').is_file(),
        'storage_id': (meta.get('bag') or {}).get('storage_id'),
        'topics': {
            **{name: {'present': name in topics,
                      'message_count': topics[name][1] if name in topics else None}
               for name in TOPICS},
            '/eval/event': {'present': '/eval/event' in topics},
        },
    }


def compare_expected(expected, computed):
    """指定された記録値を照合する。浮動小数は小数第4位まで比較する。"""
    result = {}
    for key in (*EXPECT_INTS, *EXPECT_FLOATS):
        if key not in expected:
            continue
        old, new = expected[key], computed[key]
        if key in EXPECT_FLOATS and old is not None and new is not None:
            match = round(old, 4) == round(new, 4)
        else:
            match = old == new
        result[key] = {'expected': old, 'computed': new, 'match': match}
    return result


def summary(result):
    """JSON と同じ記録値から Markdown の要約を作る。"""
    scan, contact = result['scan'], result['contact']
    completeness = result['recording_completeness']
    missing_keys = [key for key, present in completeness['meta_keys'].items() if not present]
    missing_topics = [name for name in TOPICS if not completeness['topics'][name]['present']]
    lines = [
        '# シナリオの箱コライダー照合', '',
        f'記録 **{result["input_versions"]["run_id"]}**', '',
        f'- /scan {scan["scan_count"]} 件、有限ビーム '
        f'{scan["finite_beam_count"]} / {scan["beam_count"]}',
        f'- レーザー高さの箱 {scan["boxes_at_laser_height"]} 個',
        f'- 実測最小距離 [m] {scan["min_finite_range_m"]}',
        f'- 幾何最小距離 [m] {scan["geometric_min_distance_m"]}',
        f'- 実測と幾何の差 [m] {scan["difference_m"]}',
        f'- 接触可能性のある箱 {contact["contact_box_count"]} 個',
        f'- meta の欠落キー {", ".join(missing_keys) or "なし"}',
        f'- 記録にない対象トピック {", ".join(missing_topics) or "なし"}',
        '- /eval/event は存在のみ確認する。S01 は発行しないため、無くても欠落に含めない。',
    ]
    if 'expect' in result:
        mismatches = [key for key, comparison in result['expect'].items()
                      if not comparison['match']]
        lines.append(f'- 既存記録値との不一致 {", ".join(mismatches) or "なし"}')
    return '\n'.join(lines) + '\n'


def main():
    parser = argparse.ArgumentParser(description='シナリオ記録を箱コライダーと照合する')
    parser.add_argument('run_dir', type=Path)
    parser.add_argument('--boxes', type=Path, required=True)
    parser.add_argument('--align', type=Path, required=True)
    parser.add_argument('--laser-height-m', type=float, default=0.0836)
    parser.add_argument('--laser-forward-m', type=float, default=0.05)
    parser.add_argument('--vehicle-width-m', type=float, default=0.12)
    parser.add_argument('--vehicle-height-m', type=float, default=0.12)
    parser.add_argument('--expect', type=Path)
    parser.add_argument('--out', type=Path)
    args = parser.parse_args()

    try:
        import yaml
    except ImportError as error:
        parser.exit(1, f'verify_scenario_colliders: {error}\n')

    try:
        from replay_run import bag_sha256
        sys.path.insert(0, str(Path(__file__).resolve().parents[2]
                               / 'ros2_ws/src/sim2real_bringup'))
        from sim2real_bringup.bag_io import bag_topics, read_messages

        if any(not math.isfinite(value) or value < 0
               for value in (args.laser_height_m, args.vehicle_width_m, args.vehicle_height_m)):
            raise ValueError('高さと幅は非負の有限値で指定してください')
        if not math.isfinite(args.laser_forward_m):
            raise ValueError('レーザーの前方オフセットは有限値で指定してください')
        run_dir = args.run_dir.resolve()
        scenario_path = run_dir / 'scenario.yaml'
        meta = json.loads((run_dir / 'meta.json').read_bytes())
        scenario = yaml.safe_load(scenario_path.read_text(encoding='utf-8'))
        bag = meta.get('bag') or {}
        bag_dir = (run_dir / (bag.get('path') or 'bag')).resolve()
        if args.out and any(args.out.resolve().is_relative_to(directory)
                            for directory in (run_dir, bag_dir)):
            raise ValueError(f'出力先が入力 run または bag の中にあります: {args.out}')

        boxes_bytes, align_bytes = args.boxes.read_bytes(), args.align.read_bytes()
        boxes, align = json.loads(boxes_bytes)['boxes'], json.loads(align_bytes)
        environment = scenario['environment']
        scale, scale_source = environment_scale(environment, align)
        topics = bag_topics(str(bag_dir))
        completeness = recording_completeness(meta, scenario_path, bag_dir, topics)
        odom, scans = [], []
        for topic, _, msg in read_messages(str(bag_dir), storage_id=bag.get('storage_id') or 'mcap'):
            if topic == '/odom':
                p, q = msg.pose.pose.position, msg.pose.pose.orientation
                yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y**2 + q.z**2))
                odom.append((p.x, p.y, yaw))
            elif topic == '/scan':
                scans.append(msg)
        for name, samples in (('/odom', odom), ('/scan', scans)):
            if name not in topics or not samples:
                raise ValueError(f'{bag_dir} に {name} の記録がありません')

        path = odom_path(odom, align, scale)
        laser_path = odom_path(odom, align, scale, args.laser_forward_m)
        geometry = collider_metrics(path, boxes, scale, args.laser_height_m,
                                    args.vehicle_width_m, args.vehicle_height_m,
                                    laser_path=laser_path)
        contact = {key: geometry.pop(key) for key in ('contact_box_count', 'contact_box_indices')}
        scan = {**scan_metrics(scans), **geometry}
        measured, geometric = scan['min_finite_range_m'], scan['geometric_min_distance_m']
        scan['difference_m'] = measured - geometric if None not in (measured, geometric) else None
        endpoints = dict(zip(('path_start_u', 'path_start_v', 'path_end_u', 'path_end_v'),
                             (*path[0], *path[-1])))

        git, profile = meta.get('git') or {}, meta.get('profile') or {}
        versions = {
            'run_id': meta.get('run_id'),
            'git': {'sha': git.get('sha'), 'dirty': git.get('dirty')},
            'profile': {'unit': profile.get('unit'), 'resolved_hash': profile.get('resolved_hash')},
            'bag_sha256': bag_sha256(bag_dir),
        }
        recorded_hashes = (
            ('boxes_json_sha256', boxes_bytes, environment.get('colliders') or {}),
            ('align_json_sha256', align_bytes, environment),
        )
        for key, content, recorded in recorded_hashes:
            versions[key] = hashlib.sha256(content).hexdigest()
            if recorded.get(key) is not None:
                versions[f'scenario_{key}'] = recorded[key]
                versions[f'scenario_{key}_match'] = versions[key] == recorded[key]

        result = {
            'input_versions': versions,
            'conditions': {
                'laser_height_m': args.laser_height_m,
                'laser_height_basis': LASER_HEIGHT_BASIS,
                'laser_forward_m': args.laser_forward_m,
                'laser_forward_basis': LASER_FORWARD_BASIS,
                'vehicle_width_m': args.vehicle_width_m,
                'vehicle_height_m': args.vehicle_height_m,
                'contact_basis': CONTACT_BASIS,
                'scale_factor': scale,
                'scale_factor_source': scale_source,
                'finite_beam_definition': '有限の r で range_min <= r <= range_max',
            },
            'scan': scan,
            'path': endpoints,
            'contact': contact,
            'recording_completeness': completeness,
        }
        if args.expect:
            expected = json.loads(args.expect.read_bytes())
            result['expect'] = compare_expected(expected, {**scan, **endpoints, **contact})
        output = json.dumps(result, ensure_ascii=False, indent=2, allow_nan=False) + '\n'
        if args.out:
            args.out.mkdir(parents=True)
            (args.out / 'verify.json').write_text(output, encoding='utf-8')
            (args.out / 'summary.md').write_text(summary(result), encoding='utf-8')
    except (OSError, ValueError, KeyError, TypeError, AttributeError, RuntimeError, ImportError,
            yaml.YAMLError) as error:
        parser.exit(1, f'verify_scenario_colliders: {error}\n')

    print(output, end='')
    return 0


if __name__ == '__main__':
    sys.exit(main())
