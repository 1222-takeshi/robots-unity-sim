"""腕テンプレートの形式確認（H-5）。

腕テンプレート（arm_template/）が、Issue の確認方法どおりの形に揃っている
ことを見る:

- テンプレートの関節定義が SO-101 と同じ関節契約の形式に揃っていること
  （関節名の同一性: URDF・駆動特性・較正で同じ関節名を使う。駆動特性の
  キーと較正の項目は SO-101 のものと同一の集合）。
- テンプレートと H-1 の実体化（humanoid.urdf の腕の骨格）が一致すること
  （接続点＝肩関節点の取り付け位置、関節の軸・limit、リンク質量）。
- 駆動特性の値が、ヒューマノイド側の写し（profiles/humanoid の
  upper_body.arms）と一致すること（帰属が未決定の間、二重管理の値を
  ずらさないため）。

到達・把持タスクの成立そのものは本テストには含めない（Issue の確認方法
どおり）。期待値はすべて設計値であり、H-1 の URDF が出典。
"""
import math
import os
import xml.etree.ElementTree as ET

import pytest
import yaml

_PKG_DIR = os.path.join(os.path.dirname(__file__), os.pardir)
TEMPLATE_DIR = os.path.join(_PKG_DIR, 'arm_template')
TEMPLATE_URDF = os.path.join(TEMPLATE_DIR, 'arm_template.urdf')
TEMPLATE_PROFILE = os.path.join(TEMPLATE_DIR, 'arm_profile_template.yaml')
TEMPLATE_CALIB = os.path.join(TEMPLATE_DIR, 'arm_calibration_template.yaml')
HUMANOID_URDF = os.path.join(_PKG_DIR, 'urdf', 'humanoid.urdf')


def _repo_root():
    """profiles/ と ros2_ws/ を持つ階層（リポジトリルート）を探す。"""
    cur = os.path.abspath(_PKG_DIR)
    while True:
        if (os.path.isdir(os.path.join(cur, 'profiles'))
                and os.path.isdir(os.path.join(cur, 'ros2_ws'))):
            return cur
        parent = os.path.dirname(cur)
        if parent == cur:
            raise RuntimeError('repository root not found')
        cur = parent


REPO_ROOT = _repo_root()
SO101_PROFILE = os.path.join(REPO_ROOT, 'profiles', 'so101', 'default.yaml')
SO101_CALIB = os.path.join(
    REPO_ROOT, 'ros2_ws', 'src', 'so101_hardware', 'config',
    'calibration_template.yaml')
HUMANOID_PROFILE = os.path.join(
    REPO_ROOT, 'profiles', 'humanoid', 'default.yaml')

# テンプレートの関節（並びはリンク列の順）と期待する軸・limit（設計値）。
JOINTS = ('shoulder_pitch', 'shoulder_roll', 'shoulder_yaw',
          'elbow_pitch', 'wrist_pitch', 'wrist_roll')
EXPECTED_AXES = {
    'shoulder_pitch': (0.0, 1.0, 0.0),
    'shoulder_roll': (1.0, 0.0, 0.0),
    'shoulder_yaw': (0.0, 0.0, 1.0),
    'elbow_pitch': (0.0, 1.0, 0.0),
    'wrist_pitch': (0.0, 1.0, 0.0),
    'wrist_roll': (0.0, 0.0, 1.0),
}
EXPECTED_LIMITS = {  # (lower, upper, effort, velocity)
    'shoulder_pitch': (-2.8, 1.4, 12.0, 4.0),
    'shoulder_roll': (-1.5, 1.5, 12.0, 4.0),
    'shoulder_yaw': (-1.6, 1.6, 8.0, 4.0),
    'elbow_pitch': (-2.3, 0.0, 10.0, 4.0),
    'wrist_pitch': (-1.2, 1.2, 4.0, 5.0),
    'wrist_roll': (-1.6, 1.6, 3.0, 5.0),
}
UPPER_ARM_M = 0.26       # 肩関節点 -> 肘軸
FOREARM_M = 0.24         # 肘軸 -> 手首ピッチ軸
SHOULDER_Y_M = 0.20      # 肩関節点の y 位置（±、胴体フレーム）
SHOULDER_Z_M = 0.34      # 肩関節点の z 位置（胴体フレーム）
SIDES = {'left': 1, 'right': -1}  # 側 -> y の符号

TOL = 1e-9


def _vec(text):
    return tuple(float(v) for v in text.split())


def _rot_from_rpy(rpy):
    roll, pitch, yaw = rpy
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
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
    """関節を名前で引ける最小の URDF 読み（ゼロ姿勢の FK 付き）。"""

    def __init__(self, path):
        root = ET.parse(path).getroot()
        self.name = root.get('name')
        self.joints = {}        # joint name -> joint dict
        self.joint_by_child = {}  # child link -> joint dict
        self.links = {}         # link name -> link element
        for link in root.iter('link'):
            self.links[link.get('name')] = link
        for joint in root.iter('joint'):
            origin = joint.find('origin')
            xyz = (_vec(origin.get('xyz', '0 0 0'))
                   if origin is not None else (0.0, 0.0, 0.0))
            rpy = (_vec(origin.get('rpy', '0 0 0'))
                   if origin is not None else (0.0, 0.0, 0.0))
            axis_el = joint.find('axis')
            limit_el = joint.find('limit')
            limit = None
            if limit_el is not None:
                limit = tuple(float(limit_el.get(k)) for k in
                              ('lower', 'upper', 'effort', 'velocity'))
            entry = {
                'name': joint.get('name'),
                'type': joint.get('type'),
                'parent': joint.find('parent').get('link'),
                'child': joint.find('child').get('link'),
                'xyz': xyz,
                'rpy': rpy,
                'axis': (_vec(axis_el.get('xyz'))
                         if axis_el is not None else None),
                'limit': limit,
            }
            self.joints[entry['name']] = entry
            self.joint_by_child[entry['child']] = entry

    def link_world(self, link):
        chain = []
        cur = link
        while cur in self.joint_by_child:
            chain.append(self.joint_by_child[cur])
            cur = self.joint_by_child[cur]['parent']
        rot = ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))
        pos = (0.0, 0.0, 0.0)
        for joint in reversed(chain):
            pos = _add(pos, _mat_vec(rot, joint['xyz']))
            rot = _mat_mul(rot, _rot_from_rpy(joint['rpy']))
        return rot, pos

    def mass(self, link):
        inertial = self.links[link].find('inertial')
        if inertial is None:
            return None
        return float(inertial.find('mass').get('value'))


def _load_yaml(path):
    with open(path, encoding='utf-8') as f:
        return yaml.safe_load(f)


@pytest.fixture(scope='module')
def template():
    return Urdf(TEMPLATE_URDF)


@pytest.fixture(scope='module')
def humanoid():
    return Urdf(HUMANOID_URDF)


def test_template_structure(template):
    assert template.name == 'arm_template'
    # 接続点は arm_base_link（親関節を持たない根）で、そこから hand_link
    # まで関節の並びどおりに一列に繋がる。
    assert 'arm_base_link' in template.links
    assert 'arm_base_link' not in template.joint_by_child
    parent = 'arm_base_link'
    for name in JOINTS:
        joint = template.joints[name]
        assert joint['type'] == 'revolute'
        assert joint['parent'] == parent
        parent = joint['child']
    assert parent == 'hand_link'
    # 根以外のリンクはすべて inertial を持つ（質量配分の置き場）。
    for link in template.links:
        if link == 'arm_base_link':
            continue
        assert template.mass(link) is not None, link


def test_template_axes_and_limits(template):
    for name in JOINTS:
        joint = template.joints[name]
        assert joint['axis'] == EXPECTED_AXES[name], name
        assert joint['limit'] == EXPECTED_LIMITS[name], name


def test_template_link_axis_distances(template):
    shoulder = template.link_world('shoulder_pitch_link')[1]
    elbow = template.link_world('forearm_link')[1]
    wrist = template.link_world('wrist_pitch_link')[1]
    assert abs(_dist(shoulder, elbow) - UPPER_ARM_M) < TOL
    assert abs(_dist(elbow, wrist) - FOREARM_M) < TOL


def test_instantiation_matches_humanoid(template, humanoid):
    """H-1 の実体化（humanoid.urdf の腕）がテンプレートと一致すること。"""
    for side, sign in SIDES.items():
        for name in JOINTS:
            t = template.joints[name]
            h = humanoid.joints[f'{side}_{name}']
            assert h['axis'] == t['axis'], (side, name)
            assert h['limit'] == t['limit'], (side, name)
            t_link = t['child']
            h_link = h['child']
            assert h_link == f'{side}_{t_link}', (side, name)
            assert humanoid.mass(h_link) == template.mass(t_link), \
                (side, name)
        # 接続点: 肩関節点の取り付け位置（胴体フレーム）と向き。
        mount = humanoid.joints[f'{side}_shoulder_pitch']
        assert mount['parent'] == 'torso_link'
        assert mount['xyz'] == (0.0, sign * SHOULDER_Y_M, SHOULDER_Z_M)
        assert mount['rpy'] == (0.0, 0.0, 0.0)


def test_drive_form_matches_so101(template):
    """駆動特性の形式（キー集合）が SO-101 のプロファイルと同一であること。"""
    so101 = _load_yaml(SO101_PROFILE)['/**']['ros__parameters']
    so101_drive_keys = set(so101['joints']['shoulder_pan']['drive'].keys())
    so101_servo_keys = set(so101['servo'].keys())
    fragment = _load_yaml(TEMPLATE_PROFILE)
    # 関節名の同一性: 駆動特性の関節名は URDF の関節名と同一の集合。
    assert set(fragment['joints'].keys()) == set(template.joints.keys())
    for name, section in fragment['joints'].items():
        assert set(section['drive'].keys()) == so101_drive_keys, name
    assert set(fragment['servo'].keys()) == so101_servo_keys


def test_drive_values_match_humanoid_profile(template):
    """駆動特性の値がヒューマノイド側の写し（H-2）と一致すること。"""
    fragment = _load_yaml(TEMPLATE_PROFILE)
    params = _load_yaml(HUMANOID_PROFILE)['/**']['ros__parameters']
    arms = params['upper_body']['arms']
    for side in SIDES:
        for name in JOINTS:
            assert arms[side]['drive'][name] == \
                fragment['joints'][name]['drive'], (side, name)
        assert arms[side]['servo'] == fragment['servo'], side
        geometry = arms[side]['geometry']
        assert geometry['upper_arm_m'] == UPPER_ARM_M
        assert geometry['forearm_m'] == FOREARM_M
        assert abs(geometry['shoulder_y_m']) == SHOULDER_Y_M
        assert geometry['shoulder_z_m'] == SHOULDER_Z_M


def test_calibration_form_matches_so101(template):
    """較正の形式（項目）が SO-101 の較正テンプレートと同一であること。"""
    so101 = _load_yaml(SO101_CALIB)
    calib = _load_yaml(TEMPLATE_CALIB)
    # 置き場の形: SO-101 と同じトップレベルの項目を持ち、未較正である。
    assert set(so101.keys()) <= set(calib.keys())
    assert calib['calibrated'] is False
    so101_item_keys = set(so101['joints'][0].keys())
    # 関節名の同一性と並び: 較正の関節名は URDF の関節名・並びと同一。
    assert [j['name'] for j in calib['joints']] == list(JOINTS)
    ids = []
    for entry in calib['joints']:
        assert set(entry.keys()) == so101_item_keys, entry['name']
        # 範囲は URDF の limit そのまま（SO-101 のテンプレートと同じ置き方）。
        lower, upper = template.joints[entry['name']]['limit'][:2]
        assert entry['min_rad'] == lower, entry['name']
        assert entry['max_rad'] == upper, entry['name']
        ids.append(entry['id'])
    assert len(set(ids)) == len(ids)
