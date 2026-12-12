#!/usr/bin/env python3
"""camera_ledger.py - 実行記録の bag から、記録仕様 §7 のフレーム台帳を事後に生成する。

画像の各フレームを index・stamp・カメラ姿勢・画像ハッシュで対応づけた camera_ledger.json を、
run ディレクトリの外に作る。run ディレクトリは読むだけで、何も書かない。meta.json に拡張キー
camera がある run が対象（確認対象は diffdrive）。bag を読むので ROS 2 を source した環境で使う。

使い方:
    camera_ledger.py <run_dir> [--out <dir>] [--pose-source truth|tf] [--world-frame <frame>]
                     [--max-gap-s 0.1] [--export-frames] [--require-pose]

    --out            出力先。省略時は <run_dir の親>/camera_ledger/<run_id>/。
                     run ディレクトリの中と、既に存在する場所はエラー
    --pose-source    姿勢の出所。省略時は meta の camera.truth_pose_topic があれば truth、
                     null なら tf。指定した出所が使えなくても、別の出所へは切り替えない
    --world-frame    tf のときの世界座標系（省略時 odom）。truth のときは指定できない
                     （真値トピックの header.frame_id を使う）
    --max-gap-s      補間を許す前後の標本の間隔 [s]。台帳に値を残す。合否の基準ではない
    --export-frames  frames/<index 6 桁>.png を書く（rgb8 のみ）
    --require-pose   姿勢の無いフレームが 1 つでもあれば失敗にする

終了コード 0: 台帳を書けた（姿勢の欠けは summary に出す）、1: 書けなかった。

summary の項目:
    frames                      台帳に載せたフレーム数（同じ stamp を除いた後）
    frames_without_pose         pose が null のフレーム数
    frames_without_camera_info  同じ stamp の camera_info が無いフレーム数（フレームは残す）
    duplicate_stamps_dropped    同じ stamp の後続として落とした画像の数（記録順の最初を採る）
    duplicate_stamps_conflicting
                                そのうち、採った画像と画素が違うものの数
    max_stamp_gap_s             隣り合うフレームの stamp の間隔の最大 [s]。1 フレームなら null

姿勢の扱い:
    - 取り付け（base_frame -> frame_id）は /tf_static から合成する。/tf_static に無い区間は、
      /tf の値が全標本で変わらないものに限って使う。同じ子 frame の /tf_static が
      複数回あれば、後の値を採る（tf2 と同じ）。
    - 取れないフレームは pose を null にし、pose_status に理由を残す。外挿はしない。
    - truth で真値の標本が無い場合、pose.world_frame は null になる。
"""
import argparse
from bisect import bisect_left
import hashlib
import json
import math
import os
from pathlib import Path
import shutil
import signal
import struct
import sys
import tempfile
import zlib

import yaml

from replay_run import bag_sha256, git_state, import_bag_io


TOOL_PATH = 'tools/sim2real/camera_ledger.py'
DEFAULT_MAX_GAP_S = 0.1
DEFAULT_WORLD_FRAME = 'odom'
POSE_SOURCE_NAMES = {'truth': 'sim_truth_planar', 'tf': 'tf'}
IDENTITY = ((0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0))
STATIC_TOLERANCE = 1e-9   # /tf の区間を静的とみなす成分の差

IMAGE_TYPE = 'sensor_msgs/msg/Image'
INFO_TYPE = 'sensor_msgs/msg/CameraInfo'
TRUTH_TYPE = 'geometry_msgs/msg/PoseStamped'
TF_TYPE = 'tf2_msgs/msg/TFMessage'


class LedgerError(Exception):
    pass


# ---- 計算部分（ROS 非依存） ----
# 変換は (位置 (x, y, z), 向き (x, y, z, w)) の組で、親 frame から見た子 frame の姿勢を表す。

def make_transform(position, orientation):
    """成分を float にそろえ、向きを正規化した変換を返す。"""
    p = tuple(float(v) for v in position)
    q = tuple(float(v) for v in orientation)
    norm = math.sqrt(sum(v * v for v in q))
    if not (all(math.isfinite(v) for v in p) and math.isfinite(norm) and norm > 0):
        raise LedgerError(f'姿勢の値が不正です: position={p} orientation={q}')
    return p, tuple(v / norm for v in q)


def quat_multiply(a, b):
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw,
            aw * bw - ax * bx - ay * by - az * bz)


def quat_rotate(q, v):
    conjugate = (-q[0], -q[1], -q[2], q[3])
    return quat_multiply(quat_multiply(q, (v[0], v[1], v[2], 0.0)), conjugate)[:3]


def compose(outer, inner):
    """outer（A から見た B）と inner（B から見た C）から、A から見た C を作る。"""
    rotated = quat_rotate(outer[1], inner[0])
    return make_transform(tuple(o + r for o, r in zip(outer[0], rotated)),
                          quat_multiply(outer[1], inner[1]))


def slerp(a, b, ratio):
    dot = sum(x * y for x, y in zip(a, b))
    if dot < 0:   # 近い方の弧を回る
        b, dot = tuple(-v for v in b), -dot
    if dot > 0.9995:   # ほぼ同じ向きは線形補間（後で正規化する）
        return tuple(x + (y - x) * ratio for x, y in zip(a, b))
    theta = math.acos(dot)
    wa = math.sin((1 - ratio) * theta) / math.sin(theta)
    wb = math.sin(ratio * theta) / math.sin(theta)
    return tuple(wa * x + wb * y for x, y in zip(a, b))


class Series:
    """時刻順の標本。同じ stamp は先に入れた方を採る。"""

    def __init__(self, samples):
        unique = {}
        for stamp_ns, transform in samples:
            unique.setdefault(stamp_ns, transform)
        self.stamps = sorted(unique)
        self.transforms = [unique[s] for s in self.stamps]

    def at(self, stamp_ns, max_gap_ns):
        """(変換, 'exact' | 'interpolated')。取れなければ (None, 'out_of_range')。"""
        i = bisect_left(self.stamps, stamp_ns)
        if i < len(self.stamps) and self.stamps[i] == stamp_ns:
            return self.transforms[i], 'exact'
        if i == 0 or i == len(self.stamps) or self.stamps[i] - self.stamps[i - 1] > max_gap_ns:
            return None, 'out_of_range'
        ratio = (stamp_ns - self.stamps[i - 1]) / (self.stamps[i] - self.stamps[i - 1])
        (p0, q0), (p1, q1) = self.transforms[i - 1], self.transforms[i]
        position = tuple(a + (b - a) * ratio for a, b in zip(p0, p1))
        return make_transform(position, slerp(q0, q1, ratio)), 'interpolated'


class TfTree:
    """/tf と /tf_static の標本を子 frame ごとに持つ。"""

    def __init__(self):
        self.static = {}    # child -> (parent, 変換)
        self.dynamic = {}   # child -> {parent: [(stamp_ns, 変換), ...]}

    def add_static(self, parent, child, transform):
        self.static[child] = (parent, transform)

    def add_dynamic(self, parent, child, stamp_ns, transform):
        self.dynamic.setdefault(child, {}).setdefault(parent, []).append((stamp_ns, transform))

    def edge(self, child):
        """child の親側の区間。(parent, 変換 | None, Series | None)、無ければ None。"""
        if child in self.static:
            parent, transform = self.static[child]
            return parent, transform, None
        parents = self.dynamic.get(child)
        if not parents:
            return None
        if len(parents) > 1:
            raise LedgerError(f'/tf の親 frame が途中で変わっています: {child} <- {sorted(parents)}')
        (parent, samples), = parents.items()
        return parent, None, Series(samples)

    def chain(self, ancestor, child):
        """child から ancestor まで親をたどった区間の列（child 側が先）。届かなければ None。"""
        edges, frame, seen = [], child, set()
        while frame != ancestor:
            edge = None if frame in seen else self.edge(frame)
            if edge is None:
                return None
            seen.add(frame)
            edges.append((frame, *edge))
            frame = edge[0]
        return edges

    def static_transform(self, parent, child):
        """parent から見た child の固定の変換。固定でつながらなければ None。"""
        edges = self.chain(parent, child)
        if edges is None:
            return None
        result = IDENTITY
        for _, _, transform, series in edges:
            if series is not None:
                if not _is_constant(series.transforms):
                    return None
                transform = series.transforms[0]
            result = compose(transform, result)
        return result


def _is_constant(transforms):
    first = transforms[0][0] + transforms[0][1]
    return all(abs(a - b) <= STATIC_TOLERANCE
               for t in transforms[1:] for a, b in zip(first, t[0] + t[1]))


def truth_resolver(series, base_to_camera, max_gap_ns):
    """真値（world から見た base_frame）に取り付けを合成する、stamp -> (姿勢, 状態)。"""
    def resolve(stamp_ns):
        if base_to_camera is None:
            return None, 'no_static_transform'
        if not series.stamps:
            return None, 'no_pose_topic'
        base, status = series.at(stamp_ns, max_gap_ns)
        return (None if base is None else compose(base, base_to_camera)), status
    return resolve


def tf_resolver(tree, world_frame, base_frame, frame_id, base_to_camera, max_gap_ns):
    """world_frame から frame_id への TF 連鎖を引く、stamp -> (姿勢, 状態)。"""
    chain = None if base_to_camera is None else tree.chain(world_frame, frame_id)
    mount = set()
    if base_to_camera is not None:
        mount = {edge[0] for edge in tree.chain(base_frame, frame_id)}

    def resolve(stamp_ns):
        if base_to_camera is None:
            return None, 'no_static_transform'
        if chain is None:
            return None, 'no_pose_topic'
        result, overall = IDENTITY, 'exact'
        for child, _, transform, series in chain:
            if series is not None:
                if child in mount:   # 取り付けの区間は静的と確かめてある
                    transform = series.transforms[0]
                else:
                    transform, status = series.at(stamp_ns, max_gap_ns)
                    if transform is None:
                        return None, status
                    if status == 'interpolated':
                        overall = status
            result = compose(transform, result)
        return result, overall
    return resolve


def intrinsics(width, height, distortion_model, d, k):
    """camera_info のうち、run 内で変わってはいけない内容。"""
    return {'width': int(width), 'height': int(height), 'distortion_model': str(distortion_model),
            'd': [float(v) for v in d], 'k': [float(v) for v in k]}


def single_intrinsics(infos):
    """全 camera_info が同じ内容であることを確かめて返す。"""
    if not infos:
        raise LedgerError('camera_info が 0 件です')
    if any(info != infos[0] for info in infos[1:]):
        raise LedgerError('camera_info の K・D・解像度が run の途中で変わっています')
    return infos[0]


def unpadded_pixels(width, height, step, data):
    """rgb8 の画素を、行末の詰め物を除いて返す。"""
    row = width * 3
    if step < row or len(data) < step * height:
        raise LedgerError(f'画像の大きさが合いません: width={width} height={height} '
                          f'step={step} data={len(data)}')
    view = memoryview(data)
    if step == row:
        return bytes(view[:row * height])
    return b''.join(view[y * step:y * step + row] for y in range(height))


def png_bytes(width, height, pixels):
    """詰め物の無い rgb8 の画素から PNG を作る（標準ライブラリのみ）。"""
    def chunk(kind, body):
        return (struct.pack('>I', len(body)) + kind + body
                + struct.pack('>I', zlib.crc32(kind + body)))

    row = width * 3
    view = memoryview(pixels)
    # 各行の先頭はフィルタ種別（0 = なし）
    raw = b''.join(b'\x00' + bytes(view[y * row:(y + 1) * row]) for y in range(height))
    return (b'\x89PNG\r\n\x1a\n'
            + chunk(b'IHDR', struct.pack('>IIBBBBB', width, height, 8, 2, 0, 0, 0))
            + chunk(b'IDAT', zlib.compress(raw, 6))
            + chunk(b'IEND', b''))


class FrameCollector:
    """画像を 1 件ずつ受けて、台帳に要る値だけを残す（画素は持ち続けない）。

    export_dir を渡すと PNG を受け取った順の仮の名前で書き、finish で index の名前にする。
    """

    def __init__(self, frame_id, export_dir=None):
        self.frame_id = frame_id
        self.export_dir = export_dir
        self.shape = None   # (width, height, encoding)
        self.frames = {}    # stamp (sec, nanosec) -> 記録順で最初の 1 件
        self.dropped = 0
        self.conflicting = 0

    def add(self, stamp, frame_id, width, height, encoding, step, data):
        if frame_id != self.frame_id:
            raise LedgerError(f'画像の frame_id が meta と違います: {frame_id!r} != {self.frame_id!r}')
        shape = (width, height, encoding)
        if self.shape is None:
            if self.export_dir is not None and encoding != 'rgb8':
                raise LedgerError(f'--export-frames は rgb8 だけに対応します（encoding={encoding!r}）')
            self.shape = shape
        elif shape != self.shape:
            raise LedgerError(f'画像の解像度か encoding が途中で変わっています: {self.shape} -> {shape}')

        if encoding == 'rgb8':
            pixels = unpadded_pixels(width, height, step, data)
        else:
            pixels = bytes(data)
        pixel_sha256 = hashlib.sha256(pixels).hexdigest()
        first = self.frames.get(stamp)
        if first is not None:
            self.dropped += 1
            if first['pixel_sha256'] != pixel_sha256:
                self.conflicting += 1
            return
        frame = {'data_sha256': hashlib.sha256(data).hexdigest(), 'pixel_sha256': pixel_sha256,
                 'temp': None}
        if self.export_dir is not None:
            frame['temp'] = self.export_dir / f'pending-{len(self.frames)}.png'
            frame['temp'].write_bytes(png_bytes(width, height, pixels))
        self.frames[stamp] = frame

    def finish(self):
        """stamp の昇順の [(stamp, data_sha256, 相対パス | None)]。PNG を index の名前にする。"""
        result = []
        for index, stamp in enumerate(sorted(self.frames)):
            frame = self.frames[stamp]
            file = None
            if frame['temp'] is not None:
                file = f'frames/{index:06d}.png'
                frame['temp'].rename(self.export_dir / f'{index:06d}.png')
            result.append((stamp, frame['data_sha256'], file))
        return result


def stamp_ns(stamp):
    return stamp[0] * 1_000_000_000 + stamp[1]


def pose_entry(transform):
    if transform is None:
        return None
    # + 0.0 で -0.0 を 0.0 にそろえる
    return {'position': [v + 0.0 for v in transform[0]],
            'orientation_xyzw': [v + 0.0 for v in transform[1]]}


def build_ledger(source, git, camera, pose, frames, resolve, info_stamps, dropped, conflicting):
    """台帳の中身。キーの順は記録仕様 §7.2 のとおり。

    frames は FrameCollector.finish の結果、resolve は stamp_ns -> (姿勢, 状態)。
    """
    entries = []
    for index, (stamp, data_sha256, file) in enumerate(frames):
        transform, status = resolve(stamp_ns(stamp))
        entries.append({'index': index,
                        'stamp': {'sec': stamp[0], 'nanosec': stamp[1]},
                        'data_sha256': data_sha256,
                        'file': file,
                        'pose': pose_entry(transform),
                        'pose_status': status})
    times = [stamp_ns(stamp) for stamp, _, _ in frames]
    max_gap = max((b - a for a, b in zip(times, times[1:])), default=None)
    summary = {
        'frames': len(entries),
        'frames_without_pose': sum(e['pose'] is None for e in entries),
        'frames_without_camera_info': sum(stamp not in info_stamps for stamp, _, _ in frames),
        'duplicate_stamps_dropped': dropped,
        'duplicate_stamps_conflicting': conflicting,
        'max_stamp_gap_s': None if max_gap is None else max_gap / 1e9,
    }
    return {'format': 'camera-ledger', 'version': 1, 'source': source,
            'tool': {'path': TOOL_PATH, 'git': git}, 'camera': camera, 'pose': pose,
            'summary': summary, 'frames': entries}


def ledger_json(ledger):
    return json.dumps(ledger, ensure_ascii=False, indent=2, allow_nan=False) + '\n'


def camera_meta(meta):
    """meta.json の拡張キー camera を確かめて返す。キーが無い場合と null は同じ扱い。"""
    if not isinstance(meta, dict):
        raise LedgerError('meta.json がオブジェクトではありません')
    camera = meta.get('camera')
    if camera is None:
        raise LedgerError('meta.json に camera 欄がありません')
    if not isinstance(camera, dict):
        raise LedgerError('meta.json の camera がオブジェクトではありません')
    for key in ('frame_id', 'base_frame', 'image_topic', 'info_topic', 'bag_path'):
        if not (isinstance(camera.get(key), str) and camera[key]):
            raise LedgerError(f'meta.json の camera.{key} がありません')
    truth = camera.get('truth_pose_topic')
    if truth is not None and not (isinstance(truth, str) and truth):
        raise LedgerError('meta.json の camera.truth_pose_topic が不正です')
    return camera


def output_dir(run_dir, run_id, out):
    """出力先を決め、run ディレクトリの中と既存の場所を拒む。run_dir は解決済み。"""
    if out is None:
        if not isinstance(run_id, str) or run_id in ('', '.', '..') or os.sep in run_id:
            raise LedgerError(f'run_id を出力先の名前にできません: {run_id!r}')
        out = run_dir.parent / 'camera_ledger' / run_id
    if os.path.lexists(out):
        raise LedgerError(f'出力先が既にあります: {out}')
    out = Path(out).resolve()
    if out.is_relative_to(run_dir):
        raise LedgerError(f'出力先が run ディレクトリの中にあります: {out}')
    return out


def run_bag_dir(run_dir, relative):
    """run ディレクトリからの相対パスで指す bag ディレクトリ。"""
    path = (run_dir / relative).resolve()
    if Path(relative).is_absolute() or not path.is_relative_to(run_dir):
        raise LedgerError(f'bag の場所が run ディレクトリの中の相対パスではありません: {relative}')
    if not (path / 'metadata.yaml').is_file():
        raise LedgerError(f'bag がありません（metadata.yaml が無い）: {path}')
    return path


# ---- bag の読み出し ----

def iter_messages(bag_dir, topics):
    """topics = {名前: 期待する型}。(topic, msg) を記録順に 1 件ずつ返す。

    壊れた bag を読んでも rosbag2 は例外にせず途中で終わることがあるので、読めた件数を
    metadata.yaml の件数と照合する。
    """
    recorded = import_bag_io().bag_topics(str(bag_dir))
    wanted = [name for name in topics if name in recorded]
    if not wanted:   # 空の指定は絞り込みなしになるので、ここで終える
        return
    for name in wanted:
        if recorded[name][0] != topics[name]:
            raise LedgerError(f'{name} の型が違います: {recorded[name][0]}（期待は {topics[name]}）')
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message

    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(bag_dir), storage_id='mcap'),
                rosbag2_py.ConverterOptions('cdr', 'cdr'))
    types = {name: get_message(topics[name]) for name in wanted}
    counts = dict.fromkeys(wanted, 0)
    reader.set_filter(rosbag2_py.StorageFilter(topics=wanted))
    while reader.has_next():
        name, data, _ = reader.read_next()
        counts[name] += 1
        yield name, deserialize_message(data, types[name])
    for name in wanted:
        if counts[name] != recorded[name][1]:
            raise LedgerError(f'bag を最後まで読めません: {bag_dir} の {name} は {counts[name]} 件'
                              f'（metadata.yaml は {recorded[name][1]} 件）')


def _stamp(header):
    return header.stamp.sec, header.stamp.nanosec


def _transform(translation, rotation):
    return make_transform((translation.x, translation.y, translation.z),
                          (rotation.x, rotation.y, rotation.z, rotation.w))


def read_side_data(bag_dirs, info_topic, truth_topic):
    """1 回目の読み出し。camera_info、真値、TF だけを集める。"""
    topics = {info_topic: INFO_TYPE, '/tf': TF_TYPE, '/tf_static': TF_TYPE}
    if truth_topic is not None:
        topics[truth_topic] = TRUTH_TYPE
    infos, info_stamps, truth, truth_frames, tree = [], set(), [], set(), TfTree()
    for bag_dir in bag_dirs:
        for name, msg in iter_messages(bag_dir, topics):
            if name == info_topic:
                info = intrinsics(msg.width, msg.height, msg.distortion_model, msg.d, msg.k)
                if info not in infos:
                    infos.append(info)
                info_stamps.add(_stamp(msg.header))
            elif name == truth_topic:
                truth_frames.add(msg.header.frame_id)
                truth.append((stamp_ns(_stamp(msg.header)),
                              _transform(msg.pose.position, msg.pose.orientation)))
            else:
                for t in msg.transforms:
                    transform = _transform(t.transform.translation, t.transform.rotation)
                    if name == '/tf_static':
                        tree.add_static(t.header.frame_id, t.child_frame_id, transform)
                    else:
                        tree.add_dynamic(t.header.frame_id, t.child_frame_id,
                                         stamp_ns(_stamp(t.header)), transform)
    return infos, info_stamps, truth, truth_frames, tree


def read_images(bag_dir, image_topic, collector):
    """2 回目の読み出し。画像を 1 件ずつ collector へ渡す。"""
    for _, msg in iter_messages(bag_dir, {image_topic: IMAGE_TYPE}):
        collector.add(_stamp(msg.header), msg.header.frame_id, msg.width, msg.height,
                      msg.encoding, msg.step, bytes(msg.data))


# ---- 実行部分 ----

def write_ledger(args):
    """台帳を作って出力先を返す。失敗は例外にし、出力先には何も残さない。"""
    run_dir = args.run_dir.resolve()
    with (run_dir / 'meta.json').open(encoding='utf-8') as f:
        meta = json.load(f)
    camera = camera_meta(meta)
    run_id = meta.get('run_id')
    truth_topic = camera.get('truth_pose_topic')
    pose_source = args.pose_source or ('truth' if truth_topic is not None else 'tf')
    if pose_source == 'truth' and args.world_frame is not None:
        raise LedgerError('--world-frame は --pose-source tf のときだけ指定できます')
    out = output_dir(run_dir, run_id, args.out)

    body_bag = run_bag_dir(run_dir, (meta.get('bag') or {}).get('path', 'bag'))
    camera_bag = run_bag_dir(run_dir, camera['bag_path'])
    source = {'run_id': run_id,
              'bag_sha256': bag_sha256(body_bag),
              'camera_bag_path': camera['bag_path'],
              'camera_bag_sha256': bag_sha256(camera_bag)}
    git = git_state()
    if git['sha'] is None:
        git = None

    bag_dirs = list(dict.fromkeys((body_bag, camera_bag)))
    infos, info_stamps, truth, truth_frames, tree = read_side_data(
        bag_dirs, camera['info_topic'], truth_topic if pose_source == 'truth' else None)
    info = single_intrinsics(infos)

    frame_id, base_frame = camera['frame_id'], camera['base_frame']
    base_to_camera = tree.static_transform(base_frame, frame_id)
    max_gap_ns = round(args.max_gap_s * 1e9)
    if pose_source == 'truth':
        if len(truth_frames) > 1:
            raise LedgerError(f'真値の frame_id が途中で変わっています: {sorted(truth_frames)}')
        world_frame = next(iter(truth_frames), None)
        resolve = truth_resolver(Series(truth), base_to_camera, max_gap_ns)
    else:
        world_frame = args.world_frame or DEFAULT_WORLD_FRAME
        resolve = tf_resolver(tree, world_frame, base_frame, frame_id, base_to_camera, max_gap_ns)

    out.parent.mkdir(parents=True, exist_ok=True)
    work = Path(tempfile.mkdtemp(prefix='.camera_ledger-', dir=out.parent))
    try:
        export_dir = None
        if args.export_frames:
            export_dir = work / 'frames'
            export_dir.mkdir()
        collector = FrameCollector(frame_id, export_dir)
        read_images(camera_bag, camera['image_topic'], collector)
        if collector.shape is None:
            raise LedgerError(f'画像が 0 件です: {camera["image_topic"]}')
        width, height, encoding = collector.shape
        if (width, height) != (info['width'], info['height']):
            raise LedgerError(f'画像と camera_info の解像度が違います: {width}x{height} と '
                              f'{info["width"]}x{info["height"]}')

        ledger = build_ledger(
            source, git,
            {'frame_id': frame_id, 'image_topic': camera['image_topic'],
             'width': width, 'height': height, 'encoding': encoding,
             'distortion_model': info['distortion_model'], 'd': info['d'], 'k': info['k'],
             'unit_profile': camera.get('unit_profile')},
            {'source': POSE_SOURCE_NAMES[pose_source], 'world_frame': world_frame,
             'child_frame': frame_id, 'base_frame': base_frame,
             'base_to_camera': pose_entry(base_to_camera), 'max_gap_s': args.max_gap_s},
            collector.finish(), resolve, info_stamps, collector.dropped, collector.conflicting)
        missing = ledger['summary']['frames_without_pose']
        if args.require_pose and missing:
            reasons = sorted({f['pose_status'] for f in ledger['frames'] if f['pose'] is None})
            raise LedgerError(f'姿勢の無いフレームが {missing} 件あります（{", ".join(reasons)}）')
        (work / 'camera_ledger.json').write_text(ledger_json(ledger), encoding='utf-8')

        # mkdtemp は所有者だけの権限で作るので、通常の mkdir と同じ権限にする
        umask = os.umask(0)
        os.umask(umask)
        work.chmod(0o777 & ~umask)
        if os.path.lexists(out):
            raise LedgerError(f'出力先が既にあります: {out}')
        work.rename(out)
    finally:
        if work.exists():
            shutil.rmtree(work)
    counts = ' '.join(f'{key}={value}' for key, value in ledger['summary'].items())
    print(f'camera_ledger: {out} {counts}')
    return out


def interrupt(signum, _):
    raise KeyboardInterrupt(signal.Signals(signum).name)


def parse_args(argv=None):
    p = argparse.ArgumentParser(description='実行記録の bag からフレーム台帳を作る')
    p.add_argument('run_dir', type=Path, help='run ディレクトリ')
    p.add_argument('--out', type=Path, help='出力先（run ディレクトリの外の、まだ無い場所）')
    p.add_argument('--pose-source', choices=('truth', 'tf'), help='姿勢の出所')
    p.add_argument('--world-frame', help='tf のときの世界座標系（省略時 odom）')
    p.add_argument('--max-gap-s', type=float, default=DEFAULT_MAX_GAP_S,
                   help='補間を許す前後の標本の間隔 [s]')
    p.add_argument('--export-frames', action='store_true', help='PNG の連番を書き出す')
    p.add_argument('--require-pose', action='store_true', help='姿勢の欠けがあれば失敗にする')
    a = p.parse_args(argv)
    if not (math.isfinite(a.max_gap_s) and a.max_gap_s >= 0):
        p.error('--max-gap-s は 0 以上にしてください')
    return a


def main(argv=None):
    args = parse_args(argv)
    try:
        write_ledger(args)
    except KeyboardInterrupt as e:
        print(f'camera_ledger: 中断しました（{e}）', file=sys.stderr)
        return 1
    except (LedgerError, OSError, ValueError, KeyError, TypeError, AttributeError, RuntimeError,
            ImportError, yaml.YAMLError) as e:
        print(f'camera_ledger: {e}', file=sys.stderr)
        return 1
    return 0


if __name__ == '__main__':
    # SIGTERM でも作業ディレクトリを片付ける
    signal.signal(signal.SIGTERM, interrupt)
    sys.exit(main())
