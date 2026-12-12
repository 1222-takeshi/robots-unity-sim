"""合成データでフレーム台帳の生成ツールを確かめる。

bag の読み出し層を差し替えるので ROS は使わない。MCAP を実際に書いて読む試験だけは
ROS 2 の環境が要る（無ければ skip）。
"""
import hashlib
import json
import math
from pathlib import Path
import struct
from types import SimpleNamespace as NS
import zlib

import pytest

import camera_ledger as cl
from replay_run import bag_sha256

# 光学フレーム（x 右・y 下・z 前）の向き。取り付けは前方 0.09 m・上方 0.08 m
OPTICAL_Q = (-0.5, 0.5, -0.5, 0.5)
MOUNT_P = (0.09, 0.0, 0.08)
MOUNT = cl.make_transform(MOUNT_P, OPTICAL_Q)
K = [530.47, 0.0, 1.0, 0.0, 530.47, 1.0, 0.0, 0.0, 1.0]
D = [0.0] * 5
GAP_NS = 100_000_000
RUN_ID = '20261205T010000Z_s01'
CAMERA = {'frame_id': 'camera_frame', 'base_frame': 'base_link',
          'image_topic': '/camera/image_raw', 'info_topic': '/camera/camera_info',
          'bag_path': 'bag_camera', 'truth_pose_topic': '/sim/truth', 'unit_profile': None}


def yaw_q(deg):
    half = math.radians(deg) / 2
    return (0.0, 0.0, math.sin(half), math.cos(half))


def approx(values):
    return pytest.approx(list(values), abs=1e-9)


# ---- 変換の合成と補間 ----

@pytest.mark.parametrize('yaw, position', [(0, (1.09, 2.0, 0.08)), (90, (1.0, 2.09, 0.08))])
def test_compose_matches_hand_calculation(yaw, position):
    pose = cl.compose(cl.make_transform((1, 2, 0), yaw_q(yaw)), MOUNT)
    assert list(pose[0]) == approx(position)
    # 光学フレームの軸が世界のどこを向くか。z は前、x は右、y は下
    forward, right = {0: ((1, 0, 0), (0, -1, 0)), 90: ((0, 1, 0), (1, 0, 0))}[yaw]
    assert list(cl.quat_rotate(pose[1], (0, 0, 1))) == approx(forward)
    assert list(cl.quat_rotate(pose[1], (1, 0, 0))) == approx(right)
    assert list(cl.quat_rotate(pose[1], (0, 1, 0))) == approx((0, 0, -1))


def test_series_exact_interpolated_and_out_of_range():
    series = cl.Series([
        (GAP_NS, cl.make_transform((1, 0, 0), yaw_q(90))),
        (0, cl.make_transform((0, 0, 0), yaw_q(0))),
        (0, cl.make_transform((9, 9, 9), yaw_q(0))),   # 同じ stamp は先の方
        (3 * GAP_NS, cl.make_transform((3, 0, 0), yaw_q(90))),
    ])
    pose, status = series.at(0, GAP_NS)
    assert status == 'exact' and list(pose[0]) == approx((0, 0, 0))
    pose, status = series.at(GAP_NS // 4, GAP_NS)
    assert status == 'interpolated'
    assert list(pose[0]) == approx((0.25, 0, 0))
    assert list(pose[1]) == approx(yaw_q(22.5))
    assert series.at(-1, GAP_NS) == (None, 'out_of_range')
    assert series.at(3 * GAP_NS + 1, GAP_NS) == (None, 'out_of_range')
    assert series.at(2 * GAP_NS, GAP_NS) == (None, 'out_of_range')          # 間隔超過
    assert series.at(2 * GAP_NS, 2 * GAP_NS)[1] == 'interpolated'


def test_slerp_takes_short_way():
    negated = tuple(-v for v in yaw_q(90))
    q = cl.make_transform((0, 0, 0), cl.slerp(yaw_q(0), negated, 0.5))[1]
    assert list(q) == approx(yaw_q(45))


def test_static_transform_from_tf_static_or_constant_tf():
    tree = cl.TfTree()
    tree.add_static('base_link', 'mast', cl.make_transform((0.09, 0, 0), yaw_q(0)))
    tree.add_dynamic('mast', 'camera_frame', 0, cl.make_transform((0, 0, 0.08), OPTICAL_Q))
    tree.add_dynamic('mast', 'camera_frame', 1, cl.make_transform((0, 0, 0.08), OPTICAL_Q))
    mount = tree.static_transform('base_link', 'camera_frame')
    assert list(mount[0]) == approx(MOUNT_P) and list(mount[1]) == approx(OPTICAL_Q)
    tree.add_dynamic('mast', 'camera_frame', 2, cl.make_transform((0, 0, 0.2), OPTICAL_Q))
    assert tree.static_transform('base_link', 'camera_frame') is None   # 動く区間は静的でない
    assert tree.static_transform('base_link', 'no_such_frame') is None


# ---- 合成 run（読み出し層を差し替える） ----

def vec(values, names='xyz'):
    return NS(**dict(zip(names, values)))


def header(stamp, frame_id):
    return NS(stamp=NS(sec=stamp[0], nanosec=stamp[1]), frame_id=frame_id)


def pixels(seed, width=2, height=2):
    return bytes((seed + i) % 256 for i in range(width * height * 3))


def image(stamp, seed=0, frame_id='camera_frame', encoding='rgb8', pad=0):
    row = pixels(seed)
    data = b''.join(row[y * 6:(y + 1) * 6] + b'\xee' * pad for y in range(2))
    return NS(header=header(stamp, frame_id), width=2, height=2, encoding=encoding,
              step=6 + pad, data=data)


def info(stamp, k=K, width=2):
    return NS(header=header(stamp, 'camera_frame'), width=width, height=2,
              distortion_model='plumb_bob', d=D, k=k)


def truth(stamp, x, yaw=0, frame_id='map'):
    return NS(header=header(stamp, frame_id),
              pose=NS(position=vec((x, 0.0, 0.0)), orientation=vec(yaw_q(yaw), 'xyzw')))


def tf(parent, child, position, q=(0.0, 0.0, 0.0, 1.0), stamp=(0, 0)):
    return NS(transforms=[NS(header=header(stamp, parent), child_frame_id=child,
                             transform=NS(translation=vec(position), rotation=vec(q, 'xyzw')))])


def mount_tf():
    return tf('base_link', 'camera_frame', MOUNT_P, OPTICAL_Q)


STAMPS = [(10, 0), (10, 100_000_000), (10, 200_000_000)]


def default_bags():
    camera = []
    for i, stamp in enumerate(STAMPS):
        camera += [('/camera/image_raw', image(stamp, i)), ('/camera/camera_info', info(stamp)),
                   ('/sim/truth', truth(stamp, float(i)))]
    return {'bag': [('/tf_static', mount_tf())], 'bag_camera': camera}


def make_run(root, monkeypatch, bags=None, camera=CAMERA):
    """ファイルは中身の違う目印だけを置き、読み出しは bags の内容を返すようにする。"""
    bags = default_bags() if bags is None else bags
    run_dir = root / RUN_ID
    for name in ('bag', 'bag_camera'):
        (run_dir / name).mkdir(parents=True)
        (run_dir / name / 'metadata.yaml').write_text(f'{name}\n', encoding='utf-8')
    meta = {'robot': 'diffdrive', 'run_id': RUN_ID, 'bag': {'storage_id': 'mcap', 'path': 'bag'}}
    if camera is not None:
        meta['camera'] = camera
    (run_dir / 'meta.json').write_text(json.dumps(meta), encoding='utf-8')

    def fake_iter(bag_dir, topics):
        yield from [(t, m) for t, m in bags[Path(bag_dir).name] if t in topics]

    monkeypatch.setattr(cl, 'iter_messages', fake_iter)
    return run_dir


def tree_hash(root):
    return {str(p.relative_to(root)): hashlib.sha256(p.read_bytes()).hexdigest() if p.is_file() else None
            for p in sorted(root.rglob('*'))}


def default_out(root):
    return root / 'camera_ledger' / RUN_ID


def run_ledger(run_dir, *options):
    assert cl.main([str(run_dir), *options]) == 0
    return json.loads((default_out(run_dir.parent) / 'camera_ledger.json').read_text(encoding='utf-8'))


def assert_fails(run_dir, capsys, message, *options):
    assert cl.main([str(run_dir), *options]) == 1
    assert message in capsys.readouterr().err
    ledger_root = run_dir.parent / 'camera_ledger'
    assert not ledger_root.exists() or list(ledger_root.iterdir()) == []   # 中途半端に残さない


def test_ledger_structure(tmp_path, monkeypatch):
    run_dir = make_run(tmp_path, monkeypatch)
    before = tree_hash(run_dir)
    ledger = run_ledger(run_dir, '--require-pose')
    assert tree_hash(run_dir) == before

    assert list(ledger) == ['format', 'version', 'source', 'tool', 'camera', 'pose', 'summary', 'frames']
    assert ledger['source'] == {'run_id': RUN_ID, 'bag_sha256': bag_sha256(run_dir / 'bag'),
                                'camera_bag_path': 'bag_camera',
                                'camera_bag_sha256': bag_sha256(run_dir / 'bag_camera')}
    assert ledger['tool']['path'] == 'tools/sim2real/camera_ledger.py'
    assert ledger['camera'] == {'frame_id': 'camera_frame', 'image_topic': '/camera/image_raw',
                                'width': 2, 'height': 2, 'encoding': 'rgb8',
                                'distortion_model': 'plumb_bob', 'd': D, 'k': K,
                                'unit_profile': None}
    pose = ledger['pose']
    assert (pose['source'], pose['world_frame'], pose['child_frame'], pose['base_frame'],
            pose['max_gap_s']) == ('sim_truth_planar', 'map', 'camera_frame', 'base_link', 0.1)
    assert pose['base_to_camera']['position'] == approx(MOUNT_P)
    assert ledger['summary'] == {'frames': 3, 'frames_without_pose': 0,
                                 'frames_without_camera_info': 0, 'duplicate_stamps_dropped': 0,
                                 'duplicate_stamps_conflicting': 0, 'max_stamp_gap_s': 0.1}
    frame = ledger['frames'][1]
    assert list(frame) == ['index', 'stamp', 'data_sha256', 'file', 'pose', 'pose_status']
    assert frame['index'] == 1
    assert frame['stamp'] == {'sec': 10, 'nanosec': 100_000_000}
    assert frame['data_sha256'] == hashlib.sha256(pixels(1)).hexdigest()
    assert frame['file'] is None
    assert frame['pose']['position'] == approx((1.09, 0, 0.08))
    assert frame['pose']['orientation_xyzw'] == approx(OPTICAL_Q)
    assert frame['pose_status'] == 'exact'
    assert not (default_out(tmp_path) / 'frames').exists()
    assert [p.name for p in default_out(tmp_path).iterdir()] == ['camera_ledger.json']


def test_same_input_gives_same_bytes(tmp_path, monkeypatch):
    run_dir = make_run(tmp_path, monkeypatch)
    for name in ('a', 'b'):
        assert cl.main([str(run_dir), '--out', str(tmp_path / name), '--export-frames']) == 0
    assert tree_hash(tmp_path / 'a') == tree_hash(tmp_path / 'b')
    assert 'camera_ledger.json' in tree_hash(tmp_path / 'a')


def test_interpolated_and_out_of_range(tmp_path, monkeypatch):
    bags = default_bags()
    bags['bag_camera'] = [(t, m) for t, m in bags['bag_camera'] if t != '/sim/truth']
    bags['bag_camera'] += [('/sim/truth', truth((10, 50_000_000), 0.0)),
                           ('/sim/truth', truth((10, 150_000_000), 1.0))]
    ledger = run_ledger(make_run(tmp_path, monkeypatch, bags))
    assert [f['pose_status'] for f in ledger['frames']] == ['out_of_range', 'interpolated',
                                                          'out_of_range']
    assert ledger['frames'][0]['pose'] is None
    assert ledger['frames'][1]['pose']['position'] == approx((0.59, 0, 0.08))
    assert ledger['summary']['frames_without_pose'] == 2


def test_gap_over_max_gap(tmp_path, monkeypatch):
    bags = default_bags()
    bags['bag_camera'] = [(t, m) for t, m in bags['bag_camera']
                          if not (t == '/sim/truth' and m.header.stamp.nanosec == 100_000_000)]
    run_dir = make_run(tmp_path, monkeypatch, bags)
    assert run_ledger(run_dir)['frames'][1]['pose_status'] == 'out_of_range'
    assert cl.main([str(run_dir), '--out', str(tmp_path / 'wide'), '--max-gap-s', '0.2']) == 0
    wide = json.loads((tmp_path / 'wide/camera_ledger.json').read_text(encoding='utf-8'))
    assert wide['frames'][1]['pose_status'] == 'interpolated'
    assert wide['pose']['max_gap_s'] == 0.2


def test_require_pose_fails_and_leaves_nothing(tmp_path, monkeypatch, capsys):
    bags = default_bags()
    bags['bag_camera'] = bags['bag_camera'][:-1]   # 最後の真値が無い
    run_dir = make_run(tmp_path, monkeypatch, bags)
    assert_fails(run_dir, capsys, 'out_of_range', '--require-pose', '--export-frames')


def test_no_static_transform(tmp_path, monkeypatch):
    bags = default_bags()
    bags['bag'] = [('/tf_static', tf('base_link', 'laser', (0, 0, 0)))]
    ledger = run_ledger(make_run(tmp_path, monkeypatch, bags))
    assert {f['pose_status'] for f in ledger['frames']} == {'no_static_transform'}
    assert ledger['pose']['base_to_camera'] is None
    assert ledger['summary']['frames'] == ledger['summary']['frames_without_pose'] == 3


def test_missing_truth_does_not_fall_back_to_tf(tmp_path, monkeypatch):
    bags = default_bags()
    bags['bag_camera'] = [(t, m) for t, m in bags['bag_camera'] if t != '/sim/truth']
    bags['bag'] += [('/tf', tf('odom', 'base_link', (5, 0, 0), stamp=s)) for s in STAMPS]
    ledger = run_ledger(make_run(tmp_path, monkeypatch, bags))
    assert ledger['pose']['source'] == 'sim_truth_planar'
    assert ledger['pose']['world_frame'] is None
    assert {(f['pose'], f['pose_status']) for f in ledger['frames']} == {(None, 'no_pose_topic')}


def test_tf_source(tmp_path, monkeypatch):
    bags = default_bags()
    bags['bag'] += [('/tf', tf('odom', 'base_link', (5, 0, 0), stamp=STAMPS[0])),
                    ('/tf', tf('odom', 'base_link', (7, 0, 0), stamp=STAMPS[2])),
                    ('/tf', tf('map', 'odom', (0, 1, 0), stamp=STAMPS[0])),
                    ('/tf', tf('map', 'odom', (0, 1, 0), stamp=STAMPS[2]))]
    camera = dict(CAMERA, truth_pose_topic=None)
    run_dir = make_run(tmp_path, monkeypatch, bags, camera)
    ledger = run_ledger(run_dir, '--max-gap-s', '0.2')
    assert (ledger['pose']['source'], ledger['pose']['world_frame']) == ('tf', 'odom')
    assert [f['pose_status'] for f in ledger['frames']] == ['exact', 'interpolated', 'exact']
    assert ledger['frames'][1]['pose']['position'] == approx((6.09, 0, 0.08))
    out = tmp_path / 'map'
    assert cl.main([str(run_dir), '--out', str(out), '--world-frame', 'map',
                    '--max-gap-s', '0.2']) == 0
    mapped = json.loads((out / 'camera_ledger.json').read_text(encoding='utf-8'))
    assert mapped['frames'][1]['pose']['position'] == approx((6.09, 1, 0.08))


def test_tf_source_without_tf(tmp_path, monkeypatch):
    # 真値があっても、tf を指定したら真値へは切り替えない
    ledger = run_ledger(make_run(tmp_path, monkeypatch), '--pose-source', 'tf')
    assert ledger['pose']['source'] == 'tf'
    assert {f['pose_status'] for f in ledger['frames']} == {'no_pose_topic'}


def test_world_frame_is_rejected_with_truth(tmp_path, monkeypatch, capsys):
    run_dir = make_run(tmp_path, monkeypatch)
    assert_fails(run_dir, capsys, '--world-frame', '--world-frame', 'map')


def test_duplicates_and_unordered_input(tmp_path, monkeypatch):
    bags = default_bags()
    bags['bag_camera'] = [(t, m) for t, m in bags['bag_camera'] if t != '/camera/image_raw']
    bags['bag_camera'] += [('/camera/image_raw', m) for m in (
        image(STAMPS[2], 2), image(STAMPS[0], 0), image(STAMPS[1], 1),
        image(STAMPS[0], 0),            # 同じ stamp・同じ画素
        image(STAMPS[0], 0, pad=2),     # 詰め物だけが違う
        image(STAMPS[1], 99))]          # 同じ stamp・画素違い
    ledger = run_ledger(make_run(tmp_path, monkeypatch, bags), '--export-frames')
    assert [f['stamp']['nanosec'] for f in ledger['frames']] == [0, 100_000_000, 200_000_000]
    assert [f['data_sha256'] for f in ledger['frames']] == [
        hashlib.sha256(pixels(i)).hexdigest() for i in range(3)]
    assert ledger['summary']['duplicate_stamps_dropped'] == 3
    assert ledger['summary']['duplicate_stamps_conflicting'] == 1
    frames = default_out(tmp_path) / 'frames'
    assert sorted(p.name for p in frames.iterdir()) == ['000000.png', '000001.png', '000002.png']
    for i, frame in enumerate(ledger['frames']):
        assert frame['file'] == f'frames/{i:06d}.png'
        assert decode_png((default_out(tmp_path) / frame['file']).read_bytes()) == (2, 2, pixels(i))


def test_missing_camera_info_keeps_frame(tmp_path, monkeypatch):
    bags = default_bags()
    bags['bag_camera'] = [(t, m) for t, m in bags['bag_camera']
                          if not (t == '/camera/camera_info' and m.header.stamp.nanosec == 100_000_000)]
    ledger = run_ledger(make_run(tmp_path, monkeypatch, bags))
    assert ledger['summary']['frames'] == 3
    assert ledger['summary']['frames_without_camera_info'] == 1


@pytest.mark.parametrize('bags_edit, message', [
    (lambda c: c + [('/camera/camera_info', info((11, 0), k=[1.0] * 9))], '途中で変わって'),
    (lambda c: c + [('/camera/camera_info', info((11, 0), width=4))], '途中で変わって'),
    (lambda c: [(t, m) for t, m in c if t != '/camera/camera_info'], 'camera_info が 0 件'),
    (lambda c: [(t, m) for t, m in c if t != '/camera/image_raw'], '画像が 0 件'),
    (lambda c: c + [('/camera/image_raw', image((11, 0), frame_id='other'))], 'frame_id'),
    (lambda c: c + [('/camera/image_raw', image((11, 0), encoding='bgr8'))], 'encoding'),
    (lambda c: c + [('/sim/truth', truth((11, 0), 0.0, frame_id='odom'))], '真値の frame_id'),
])
def test_bad_input_fails(tmp_path, monkeypatch, capsys, bags_edit, message):
    bags = default_bags()
    bags['bag_camera'] = bags_edit(bags['bag_camera'])
    run_dir = make_run(tmp_path, monkeypatch, bags)
    assert_fails(run_dir, capsys, message, '--export-frames')


@pytest.mark.parametrize('camera', [None, 'absent'])
def test_no_camera_key_fails(tmp_path, monkeypatch, capsys, camera):
    run_dir = make_run(tmp_path, monkeypatch, camera=None)
    if camera is None:
        meta = json.loads((run_dir / 'meta.json').read_text(encoding='utf-8'))
        (run_dir / 'meta.json').write_text(json.dumps(dict(meta, camera=None)), encoding='utf-8')
    assert_fails(run_dir, capsys, 'camera 欄がありません')


def test_unreadable_bag_fails(tmp_path, monkeypatch, capsys):
    run_dir = make_run(tmp_path, monkeypatch)
    (run_dir / 'bag_camera/metadata.yaml').unlink()
    assert_fails(run_dir, capsys, 'bag がありません')


def test_other_encoding_without_export(tmp_path, monkeypatch, capsys):
    bags = default_bags()
    bags['bag_camera'] = [(t, image((m.header.stamp.sec, m.header.stamp.nanosec), encoding='bgr8')
                           if t == '/camera/image_raw' else m) for t, m in bags['bag_camera']]
    run_dir = make_run(tmp_path, monkeypatch, bags)
    assert_fails(run_dir, capsys, 'rgb8', '--export-frames')
    assert run_ledger(run_dir)['camera']['encoding'] == 'bgr8'


def test_output_location_is_checked(tmp_path, monkeypatch, capsys):
    run_dir = make_run(tmp_path, monkeypatch)
    before = tree_hash(run_dir)
    (tmp_path / 'link').symlink_to(run_dir)
    for out in (run_dir / 'ledger', run_dir / 'bag' / 'x', tmp_path / 'link' / 'ledger'):
        assert cl.main([str(run_dir), '--out', str(out)]) == 1
        assert 'run ディレクトリの中' in capsys.readouterr().err
    (tmp_path / 'exists').mkdir()   # 空でも既存の場所には書かない
    (tmp_path / 'dangling').symlink_to(tmp_path / 'nowhere')
    for out in (run_dir, tmp_path / 'exists', tmp_path / 'dangling'):
        assert cl.main([str(run_dir), '--out', str(out)]) == 1
        assert '既にあります' in capsys.readouterr().err
    assert list((tmp_path / 'exists').iterdir()) == []
    assert tree_hash(run_dir) == before


# ---- PNG ----

def decode_png(blob):
    """このツールが書く形（8 bit RGB、フィルタなし）の PNG を (幅, 高さ, 画素) に戻す。"""
    assert blob[:8] == b'\x89PNG\r\n\x1a\n'
    chunks, i = {}, 8
    while i < len(blob):
        length, = struct.unpack('>I', blob[i:i + 4])
        kind, body = blob[i + 4:i + 8], blob[i + 8:i + 8 + length]
        assert struct.unpack('>I', blob[i + 8 + length:i + 12 + length])[0] == zlib.crc32(kind + body)
        chunks[kind] = body
        i += 12 + length
    width, height, *rest = struct.unpack('>IIBBBBB', chunks[b'IHDR'])
    assert rest == [8, 2, 0, 0, 0] and chunks[b'IEND'] == b''
    raw = zlib.decompress(chunks[b'IDAT'])
    row = width * 3 + 1
    assert len(raw) == row * height and all(raw[y * row] == 0 for y in range(height))
    return width, height, b''.join(raw[y * row + 1:(y + 1) * row] for y in range(height))


@pytest.mark.parametrize('pad', [0, 5])
def test_png_round_trip(pad):
    width, height = 3, 2
    expected = pixels(7, width, height)
    data = b''.join(expected[y * 9:(y + 1) * 9] + b'\xee' * pad for y in range(height))
    stripped = cl.unpadded_pixels(width, height, 9 + pad, data)
    assert decode_png(cl.png_bytes(width, height, stripped)) == (width, height, expected)


def test_short_image_data():
    with pytest.raises(cl.LedgerError):
        cl.unpadded_pixels(2, 2, 6, bytes(11))
    with pytest.raises(cl.LedgerError):
        cl.unpadded_pixels(2, 2, 5, bytes(12))


# ---- 実際の MCAP ----

def write_mcap_run(root):
    """本体 bag に /tf_static、bag_camera に画像・camera_info・真値を持つ run を書く。"""
    pytest.importorskip('rosbag2_py')
    from geometry_msgs.msg import PoseStamped, TransformStamped
    from sensor_msgs.msg import CameraInfo, Image
    from tf2_msgs.msg import TFMessage

    bag_io = cl.import_bag_io()
    run_dir = root / RUN_ID
    run_dir.mkdir()

    static = TransformStamped()
    static.header.frame_id, static.child_frame_id = 'base_link', 'camera_frame'
    t, r = static.transform.translation, static.transform.rotation
    t.x, t.y, t.z = MOUNT_P
    r.x, r.y, r.z, r.w = OPTICAL_Q
    bag_io.write_bag(str(run_dir / 'bag'), {'/tf_static': 'tf2_msgs/msg/TFMessage'},
                     [('/tf_static', 1, TFMessage(transforms=[static]))])

    messages = []
    for i, (sec, nanosec) in enumerate(STAMPS):
        img = Image(width=2, height=2, encoding='rgb8', step=8)
        img.data = b''.join(pixels(i)[y * 6:(y + 1) * 6] + b'\xee\xee' for y in range(2))
        cam = CameraInfo(width=2, height=2, distortion_model='plumb_bob', d=D, k=K)
        pose = PoseStamped()
        pose.pose.position.x = float(i)
        _, _, pose.pose.orientation.z, pose.pose.orientation.w = yaw_q(90)
        for topic, msg, frame_id in (('/camera/image_raw', img, 'camera_frame'),
                                     ('/camera/camera_info', cam, 'camera_frame'),
                                     ('/sim/truth', pose, 'map')):
            msg.header.stamp.sec, msg.header.stamp.nanosec = sec, nanosec
            msg.header.frame_id = frame_id
            messages.append((topic, len(messages) + 1, msg))
    bag_io.write_bag(str(run_dir / 'bag_camera'),
                     {'/camera/image_raw': 'sensor_msgs/msg/Image',
                      '/camera/camera_info': 'sensor_msgs/msg/CameraInfo',
                      '/sim/truth': 'geometry_msgs/msg/PoseStamped'}, messages)
    (run_dir / 'meta.json').write_text(
        json.dumps({'run_id': RUN_ID, 'bag': {'storage_id': 'mcap', 'path': 'bag'},
                    'camera': CAMERA}), encoding='utf-8')
    return run_dir


def test_real_mcap(tmp_path):
    run_dir = write_mcap_run(tmp_path)
    before = tree_hash(run_dir)
    ledger = run_ledger(run_dir, '--export-frames', '--require-pose')
    first = (default_out(tmp_path) / 'camera_ledger.json').read_bytes()
    assert cl.main([str(run_dir), '--out', str(tmp_path / 'again'), '--export-frames']) == 0
    assert (tmp_path / 'again/camera_ledger.json').read_bytes() == first
    assert tree_hash(run_dir) == before

    assert ledger['summary']['frames'] == 3
    assert ledger['summary']['frames_without_camera_info'] == 0
    assert ledger['camera']['k'] == K
    assert ledger['camera']['d'] == D
    assert ledger['pose']['world_frame'] == 'map'
    for i, frame in enumerate(ledger['frames']):
        assert frame['pose_status'] == 'exact'
        assert frame['pose']['position'] == approx((i, 0.09, 0.08))
        assert decode_png((default_out(tmp_path) / frame['file']).read_bytes()) == (2, 2, pixels(i))


def test_truncated_mcap_fails(tmp_path, capsys):
    run_dir = write_mcap_run(tmp_path)
    mcap, = (run_dir / 'bag_camera').glob('*.mcap')
    data = mcap.read_bytes()
    mcap.write_bytes(data[:len(data) // 2])
    assert_fails(run_dir, capsys, 'camera_ledger:', '--export-frames')
