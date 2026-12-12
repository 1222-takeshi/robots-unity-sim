"""URDF の幾何検査（H-1）。

Q-1（quadruped_description）で掛けた検査と同型の検査を本 URDF にも掛ける:
「リンク軸間距離が設計値と一致すること」をゼロ姿勢の FK で確認し、あわせて
股・肩の配置、足裏の面（ソールポリゴン）の置き場、リンク形状が軸間距離を
覆うこと（span 検査）を見る。

期待値はすべて設計値である。出典は設計補足メモ（2026-12-04）§3 の典型構成
（脚は股3軸・膝1軸・足首2軸、腰、腕、頭）に基づく案であり、実機の実測値や
一次情報で確定した値ではない（補足 §9）。関節構成の確定値は対象機の具体化に
依存する残る判断点のため、本テストは現行の設計値の内側の整合だけを見る。

立位・歩行が成立するかどうかは新しい物差しになるため、本テストには含めない。
"""
import math
import os
import xml.etree.ElementTree as ET

import pytest

URDF_PATH = os.path.join(os.path.dirname(__file__), os.pardir,
                         'urdf', 'humanoid.urdf')

# 設計値（単位 m）。URDF ヘッダの表と一致させること。
HIP_Y_M = 0.095          # 股関節点の y 位置（±）
HIP_Z_M = -0.020         # 股関節点の z 位置（base_link = 骨盤中心）
THIGH_M = 0.28           # 股ピッチ軸 -> 膝軸
SHANK_M = 0.28           # 膝軸 -> 足首軸
SOLE_DROP_M = 0.06       # 足首軸 -> 足裏面
FOOT_X_M = 0.23          # 足裏ポリゴンの x 寸法
FOOT_Y_M = 0.095         # 足裏ポリゴンの y 寸法
SHOULDER_Y_M = 0.20      # 肩関節点の y 位置（±、胴体フレーム）
UPPER_ARM_M = 0.26       # 肩関節点 -> 肘軸
FOREARM_M = 0.24         # 肘軸 -> 手首ピッチ軸

SIDES = {'left': 1, 'right': -1}  # 側 -> y の符号

# 関節名 -> 期待する軸（設計値の規約、URDF ヘッダ参照）
EXPECTED_AXES = {}
for _side in SIDES:
    EXPECTED_AXES.update({
        f'{_side}_hip_yaw': (0.0, 0.0, 1.0),
        f'{_side}_hip_roll': (1.0, 0.0, 0.0),
        f'{_side}_hip_pitch': (0.0, 1.0, 0.0),
        f'{_side}_knee_pitch': (0.0, 1.0, 0.0),
        f'{_side}_ankle_pitch': (0.0, 1.0, 0.0),
        f'{_side}_ankle_roll': (1.0, 0.0, 0.0),
        f'{_side}_shoulder_pitch': (0.0, 1.0, 0.0),
        f'{_side}_shoulder_roll': (1.0, 0.0, 0.0),
        f'{_side}_shoulder_yaw': (0.0, 0.0, 1.0),
        f'{_side}_elbow_pitch': (0.0, 1.0, 0.0),
        f'{_side}_wrist_pitch': (0.0, 1.0, 0.0),
        f'{_side}_wrist_roll': (0.0, 0.0, 1.0),
    })
EXPECTED_AXES.update({
    'waist_yaw': (0.0, 0.0, 1.0),
    'waist_pitch': (0.0, 1.0, 0.0),
    'neck_yaw': (0.0, 0.0, 1.0),
    'neck_pitch': (0.0, 1.0, 0.0),
})

TOL = 1e-9


def _vec(text):
    return tuple(float(v) for v in text.split())


def _rot_from_rpy(rpy):
    """URDF の rpy（固定軸 roll-pitch-yaw）から回転行列を作る。"""
    roll, pitch, yaw = rpy
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    # R = Rz(yaw) * Ry(pitch) * Rx(roll)
    return (
        (cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr),
        (sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr),
        (-sp, cp * sr, cp * cr),
    )


def _mat_vec(m, v):
    return tuple(sum(row[i] * v[i] for i in range(3)) for row in m)


def _mat_mul(a, b):
    return tuple(
        tuple(sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3))
        for i in range(3))


def _add(a, b):
    return tuple(a[i] + b[i] for i in range(3))


def _dist(a, b):
    return math.sqrt(sum((a[i] - b[i]) ** 2 for i in range(3)))


class Urdf:
    def __init__(self, path):
        root = ET.parse(path).getroot()
        self.name = root.get('name')
        self.joints = {}   # child link -> joint dict
        self.links = {}
        for link in root.iter('link'):
            self.links[link.get('name')] = link
        for joint in root.iter('joint'):
            origin = joint.find('origin')
            xyz = _vec(origin.get('xyz', '0 0 0')) if origin is not None else (0.0, 0.0, 0.0)
            rpy = _vec(origin.get('rpy', '0 0 0')) if origin is not None else (0.0, 0.0, 0.0)
            axis_el = joint.find('axis')
            limit_el = joint.find('limit')
            self.joints[joint.find('child').get('link')] = {
                'name': joint.get('name'),
                'type': joint.get('type'),
                'parent': joint.find('parent').get('link'),
                'xyz': xyz,
                'rpy': rpy,
                'axis': _vec(axis_el.get('xyz')) if axis_el is not None else None,
                'limit': limit_el,
            }

    def link_world(self, link):
        """ゼロ姿勢でのリンクフレームの (回転, 位置)。base_link を原点とする。"""
        chain = []
        cur = link
        while cur in self.joints:
            chain.append(self.joints[cur])
            cur = self.joints[cur]['parent']
        rot = ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))
        pos = (0.0, 0.0, 0.0)
        for joint in reversed(chain):
            pos = _add(pos, _mat_vec(rot, joint['xyz']))
            rot = _mat_mul(rot, _rot_from_rpy(joint['rpy']))
        return rot, pos

    def joint_world_position(self, child_link):
        """関節原点（= 子リンクフレーム原点）のワールド位置。"""
        return self.link_world(child_link)[1]


@pytest.fixture(scope='module')
def urdf():
    return Urdf(URDF_PATH)


def test_structure(urdf):
    assert urdf.name == 'humanoid'
    revolute = sorted(j['name'] for j in urdf.joints.values()
                      if j['type'] == 'revolute')
    assert revolute == sorted(EXPECTED_AXES)


def test_hip_placement(urdf):
    for side, sy in SIDES.items():
        pos = urdf.joint_world_position(f'{side}_hip_yaw_link')
        assert pos == pytest.approx(
            (0.0, sy * HIP_Y_M, HIP_Z_M), abs=TOL), side
        # 3軸は同一点で交わる（球面股関節の設計）
        for link in (f'{side}_hip_roll_link', f'{side}_thigh_link'):
            assert urdf.joint_world_position(link) == pytest.approx(
                pos, abs=TOL), (side, link)


def test_leg_link_axis_distances(urdf):
    """股ピッチ軸 -> 膝軸が thigh、膝軸 -> 足首軸が shank と一致すること。"""
    for side in SIDES:
        hip = urdf.joint_world_position(f'{side}_thigh_link')
        knee = urdf.joint_world_position(f'{side}_shank_link')
        ankle = urdf.joint_world_position(f'{side}_ankle_pitch_link')
        assert _dist(hip, knee) == pytest.approx(THIGH_M, abs=TOL), side
        assert _dist(knee, ankle) == pytest.approx(SHANK_M, abs=TOL), side
        # 足首ロール軸も同一点
        foot = urdf.joint_world_position(f'{side}_foot_link')
        assert foot == pytest.approx(ankle, abs=TOL), side


def test_sole_polygon_place(urdf):
    """足裏は面（ポリゴン）としてモデル化する置き場があること。

    foot_link の collision box の底面が足裏ポリゴンであり、ゼロ姿勢で
    その面が base_link から見て z = 股 z - thigh - shank - SOLE_DROP に
    あり、x/y 寸法が設計値のポリゴン寸法と一致することを確認する。
    """
    expected_sole_z = HIP_Z_M - THIGH_M - SHANK_M - SOLE_DROP_M
    for side in SIDES:
        link = urdf.links[f'{side}_foot_link']
        collision = link.find('collision')
        assert collision is not None, side
        origin = collision.find('origin')
        box = collision.find('geometry/box')
        assert box is not None, side
        size = _vec(box.get('size'))
        assert size[0] == pytest.approx(FOOT_X_M, abs=TOL), side
        assert size[1] == pytest.approx(FOOT_Y_M, abs=TOL), side
        origin_xyz = _vec(origin.get('xyz', '0 0 0'))
        # ゼロ姿勢では foot フレームは回転しないため、底面の z は
        # フレーム位置 + origin z - 厚み/2 で得られる
        _, foot_pos = urdf.link_world(f'{side}_foot_link')
        sole_z = foot_pos[2] + origin_xyz[2] - size[2] / 2.0
        assert sole_z == pytest.approx(expected_sole_z, abs=TOL), side


def test_arm_link_axis_distances(urdf):
    """肩関節点 -> 肘軸が upper arm、肘軸 -> 手首軸が forearm と一致すること。"""
    for side, sy in SIDES.items():
        shoulder = urdf.joint_world_position(f'{side}_upper_arm_link')
        # 肩の3軸は同一点で交わる
        for link in (f'{side}_shoulder_pitch_link',
                     f'{side}_shoulder_roll_link'):
            assert urdf.joint_world_position(link) == pytest.approx(
                shoulder, abs=TOL), (side, link)
        assert shoulder[1] == pytest.approx(sy * SHOULDER_Y_M, abs=TOL), side
        elbow = urdf.joint_world_position(f'{side}_forearm_link')
        wrist = urdf.joint_world_position(f'{side}_wrist_pitch_link')
        assert _dist(shoulder, elbow) == pytest.approx(
            UPPER_ARM_M, abs=TOL), side
        assert _dist(elbow, wrist) == pytest.approx(
            FOREARM_M, abs=TOL), side


def test_link_visual_span(urdf):
    """Q-1 の span 検査に相当: リンク形状が軸間距離を覆う。"""
    targets = []
    for side in SIDES:
        targets += [
            (f'{side}_thigh_link', THIGH_M),
            (f'{side}_shank_link', SHANK_M),
            (f'{side}_upper_arm_link', UPPER_ARM_M),
            (f'{side}_forearm_link', FOREARM_M),
        ]
    for link_name, axis_dist in targets:
        spans = []
        for visual in urdf.links[link_name].iter('visual'):
            box = visual.find('geometry/box')
            if box is not None:
                spans.append(_vec(box.get('size'))[2])
        assert spans and max(spans) >= axis_dist, link_name


def test_joint_axes_and_limits(urdf):
    for joint in urdf.joints.values():
        if joint['type'] != 'revolute':
            continue
        expected = EXPECTED_AXES[joint['name']]
        assert joint['axis'] == pytest.approx(expected), joint['name']
        assert joint['limit'] is not None, joint['name']
        lower = float(joint['limit'].get('lower'))
        upper = float(joint['limit'].get('upper'))
        assert lower < upper, joint['name']


def test_all_links_have_inertial(urdf):
    """質量・重心・慣性は URDF の inertial 要素に設計値として持つ（補足 §3）。"""
    for name, link in urdf.links.items():
        if name == 'imu_link':
            continue  # フレームのみのリンクは quadruped と同じ扱い
        inertial = link.find('inertial')
        assert inertial is not None, name
        mass = inertial.find('mass')
        assert mass is not None and float(mass.get('value')) > 0, name
        assert inertial.find('inertia') is not None, name
