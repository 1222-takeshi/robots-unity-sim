"""URDF の幾何検査（Q-1）。

mini-quadruped 側 CAD の `cad/check_dimensions.py` が見ている検査項目のうち、
「リンク軸間距離が L1 / L2 と一致すること」を URDF にも掛ける。あわせて
股配置（FRAME_DESIGN の設計目標）と、リンク形状が軸間距離を覆うこと
（check_dimensions.py の span 検査に相当）を確認する。

期待値の出典（mini-quadruped リポジトリの一次情報）:
  - L1 = 0.050 m, L2 = 0.060 m: software/leg_ik.hpp（FIXED）
  - 股ピッチ軸の配置 x = +/-0.045 m, y = +/-0.036 m: docs/FRAME_DESIGN.md
  - 股軸の高さ z = -0.050 m（基準フレームは上面デッキ中心）:
    cad/assembly_check.py の HIP_Z

歩行が成立するかどうかは新しい物差しになるため、本テストには含めない。
"""
import math
import os
import xml.etree.ElementTree as ET

import pytest

URDF_PATH = os.path.join(os.path.dirname(__file__), os.pardir,
                         'urdf', 'quadruped.urdf')

L1_M = 0.050
L2_M = 0.060
HIP_X_M = 0.045
HIP_Y_M = 0.036
HIP_Z_M = -0.050

LEGS = {  # 脚名 -> (x の符号, y の符号)
    'fl': (1, 1),
    'fr': (1, -1),
    'rl': (-1, 1),
    'rr': (-1, -1),
}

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
    assert urdf.name == 'quadruped'
    revolute = sorted(j['name'] for j in urdf.joints.values()
                      if j['type'] == 'revolute')
    expected = sorted(f'{leg}_{joint}' for leg in LEGS
                      for joint in ('hip_pitch', 'knee'))
    assert revolute == expected


def test_hip_placement(urdf):
    for leg, (sx, sy) in LEGS.items():
        pos = urdf.joint_world_position(f'{leg}_upper_link')
        assert pos == pytest.approx(
            (sx * HIP_X_M, sy * HIP_Y_M, HIP_Z_M), abs=TOL), leg


def test_link_axis_distances(urdf):
    """check_dimensions.py の軸間距離検査: hip->knee が L1、knee->足先が L2。"""
    for leg in LEGS:
        hip = urdf.joint_world_position(f'{leg}_upper_link')
        knee = urdf.joint_world_position(f'{leg}_lower_link')
        foot = urdf.joint_world_position(f'{leg}_foot_link')
        assert _dist(hip, knee) == pytest.approx(L1_M, abs=TOL), leg
        assert _dist(knee, foot) == pytest.approx(L2_M, abs=TOL), leg


def test_link_visual_span(urdf):
    """check_dimensions.py の span 検査に相当: リンク形状が軸間距離を覆う。"""
    for leg in LEGS:
        for link_name, axis_dist in ((f'{leg}_upper_link', L1_M),
                                     (f'{leg}_lower_link', L2_M)):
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
        assert joint['axis'] == pytest.approx((0.0, 1.0, 0.0)), joint['name']
        assert joint['limit'] is not None, joint['name']
        lower = float(joint['limit'].get('lower'))
        upper = float(joint['limit'].get('upper'))
        assert lower < upper, joint['name']
