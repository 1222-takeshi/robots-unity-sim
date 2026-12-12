"""ROS を使わず、実 URDF と合成 URDF で干渉検査を確かめる。"""
import math
from pathlib import Path
import xml.etree.ElementTree as ET

import pytest

import check_quadruped_interference as cqi
from check_quadruped_interference import main

_IDENTITY = ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))


def _box(center, size, rot=None):
    return (center, rot or _IDENTITY, size)


def test_overlap_volume_axis_aligned():
    a = _box((0.0, 0.0, 0.0), (20.0, 10.0, 20.0))
    # 同じ箱同士は全体積。
    assert cqi.box_overlap_volume_mm3(a, a) == pytest.approx(4000.0)
    # 触れていない箱は 0。
    assert cqi.box_overlap_volume_mm3(
        a, _box((25.0, 0.0, 0.0), (20.0, 10.0, 20.0))) == 0.0
    assert cqi.box_overlap_volume_mm3(
        a, _box((0.0, 15.0, 0.0), (20.0, 10.0, 20.0))) == 0.0
    # 半分ずれたら半分。
    assert cqi.box_overlap_volume_mm3(
        a, _box((10.0, 0.0, 0.0), (20.0, 10.0, 20.0))) == pytest.approx(2000.0)


def test_overlap_volume_rotated():
    rot90 = cqi._rot_about_axis((0.0, 1.0, 0.0), math.pi / 2.0)
    a = _box((0.0, 0.0, 0.0), (20.0, 10.0, 30.0))
    b = _box((0.0, 0.0, 0.0), (20.0, 10.0, 30.0), rot90)
    # 90 度回すと xz の footprint が入れ替わり、重なりは 20 x 20 の正方形。
    assert cqi.box_overlap_volume_mm3(a, b) == pytest.approx(4000.0)
    rot45 = cqi._rot_about_axis((0.0, 1.0, 0.0), math.pi / 4.0)
    c = _box((0.0, 0.0, 0.0), (20.0, 10.0, 20.0))
    d = _box((0.0, 0.0, 0.0), (20.0, 10.0, 20.0), rot45)
    # 一辺 20 の正方形同士を 45 度ずらした重なりは八角形で
    # 面積 2 (sqrt(2) - 1) * 20^2。これに y の重なり 10 を掛ける。
    expected = 10.0 * 2.0 * (math.sqrt(2.0) - 1.0) * 400.0
    assert cqi.box_overlap_volume_mm3(c, d) == pytest.approx(
        expected, rel=1e-9)


def test_same_leg_boxes_overlap_by_design():
    """同一脚の上下リンク箱は膝元で重なる（CAD 側が同一脚を除外する理由）。

    検査本体がこの組を対象外にしているからこそ、現行モデルが合格する。
    """
    model = cqi.UrdfModel(cqi.DEFAULT_URDF)
    boxes = model.world_boxes({})
    upper = boxes['fl_upper_link'][0]
    lower = boxes['fl_lower_link'][0]
    assert cqi.box_overlap_volume_mm3(
        upper, lower) > cqi.INTERFERENCE_VOL_MM3


def test_current_model_passes(capsys):
    assert main([]) == 0
    out = capsys.readouterr().out
    assert 'NG' not in out
    assert out.splitlines()[-1] == 'Result: ALL PASS'


def _edited_urdf(tmp_path, edit):
    root = ET.parse(cqi.DEFAULT_URDF).getroot()
    edit(root)
    path = tmp_path / 'quadruped.urdf'
    ET.ElementTree(root).write(str(path), encoding='utf-8',
                               xml_declaration=True)
    return path


def test_deck_interference_is_detected(tmp_path, capsys):
    """デッキ箱を広げると脚リンクとの干渉として検出される。"""
    def edit(root):
        for link in root.iter('link'):
            if link.get('name') != 'base_link':
                continue
            link.find('collision/geometry/box').set(
                'size', '0.116 0.120 0.120')
            link.find('collision/origin').set('xyz', '0 0 -0.060')

    path = _edited_urdf(tmp_path, edit)
    assert main(['--urdf', str(path)]) == 1
    out = capsys.readouterr().out
    assert 'interference' in out
    assert 'ALL PASS' not in out


def test_foot_placement_failure_is_detected(tmp_path, capsys):
    """膝関節の原点をずらすと足先配置の誤差として検出される。"""
    def edit(root):
        for joint in root.iter('joint'):
            if joint.get('name', '').endswith('_knee'):
                joint.find('origin').set('xyz', '0 0 -0.040')

    path = _edited_urdf(tmp_path, edit)
    assert main(['--urdf', str(path)]) == 1
    out = capsys.readouterr().out
    assert 'foot placement' in out
    assert 'NG' in out


def test_positions_for_phase_golden():
    """歩容ノードの関節順・位相オフセット・符号規約を golden で固定する。

    値は gait_node.joint_positions_for_phase の構成（脚順 FL/FR/RL/RR、
    phase_offset [0, 0.5, 0.5, 0]、q = -a）を位相 0.1 で手組みしたもの。
    脚順の取り違えは足先配置チェックが自己整合のまま合格してしまうため、
    ここで直接固定する。
    """
    cfg = cqi.gait_params.load_config_file(str(cqi.DEFAULT_GAIT_PARAMS))
    positions = cqi.positions_for_phase(cfg, 0.1)
    expected = {
        'fl_hip_pitch': 0.458338299205, 'fl_knee': -1.039165218339,
        'fr_hip_pitch': 0.881687579257, 'fr_knee': -1.293719937605,
        'rl_hip_pitch': 0.881687579257, 'rl_knee': -1.293719937605,
        'rr_hip_pitch': 0.458338299205, 'rr_knee': -1.039165218339,
    }
    assert set(positions) == set(expected)
    for name, value in expected.items():
        assert positions[name] == pytest.approx(value, abs=1e-9), name


def test_reference_turn_overlap_is_reported(capsys):
    """旋回端の参考計測で、同側の下リンク同士の重なりが記録されること。

    合否には含めない参考計測の所見（現行モデルでの実測値）。歩容側の範囲や
    モデルが変わって重なりが消えたら、このテストが気づくためにある。
    """
    assert main([]) == 0
    out = capsys.readouterr().out
    assert 'REF turn=+1' in out and 'fr_lower_link' in out
    assert 'REF turn=-1' in out and 'fl_lower_link' in out


def test_neutral_and_turn_pose_wiring():
    """中立姿勢と旋回端の姿勢が歩容モジュールの値で構成されること。"""
    cfg = cqi.gait_params.load_config_file(str(cqi.DEFAULT_GAIT_PARAMS))
    neutral = cqi.neutral_positions(cfg)
    # gait_node.neutral_positions と同値（IK(0, hip_height) の -a1 / -a2）。
    assert neutral['fl_hip_pitch'] == pytest.approx(0.584096738211, abs=1e-9)
    assert neutral['fl_knee'] == pytest.approx(-1.061572155260, abs=1e-9)
    # 旋回端では stride の配分が変わり、姿勢列が直進と変わる。
    straight = cqi.positions_for_phase(cfg, 0.0)
    turning = cqi.positions_for_phase(cqi.cfg_with_turn(cfg, 1.0), 0.0)
    assert turning != straight


def test_leg_leg_interference_is_detected(tmp_path, capsys):
    """前後の脚を寄せると異脚同士の干渉として検出される。"""
    def edit(root):
        for joint in root.iter('joint'):
            if not joint.get('name', '').endswith('_hip_pitch'):
                continue
            origin = joint.find('origin')
            xyz = [float(v) for v in origin.get('xyz').split()]
            xyz[0] = math.copysign(0.006, xyz[0])
            origin.set('xyz', ' '.join(str(v) for v in xyz))

    path = _edited_urdf(tmp_path, edit)
    assert main(['--urdf', str(path)]) == 1
    out = capsys.readouterr().out
    assert 'interference' in out
    assert 'fl_upper_link' in out and 'rl_upper_link' in out


def test_rotated_collision_is_input_error(tmp_path):
    """y 軸まわりでない姿勢の collision は黙って近似せず入力エラーにする。"""
    def edit(root):
        for link in root.iter('link'):
            if link.get('name') == 'base_link':
                link.find('collision/origin').set('rpy', '0.3 0 0')

    path = _edited_urdf(tmp_path, edit)
    assert main(['--urdf', str(path)]) == 2


def test_missing_urdf_is_input_error(tmp_path):
    assert main(['--urdf', str(tmp_path / 'nope.urdf')]) == 2


def test_missing_gait_params_is_input_error(tmp_path):
    assert main(['--gait-params', str(tmp_path / 'nope.yaml')]) == 2
