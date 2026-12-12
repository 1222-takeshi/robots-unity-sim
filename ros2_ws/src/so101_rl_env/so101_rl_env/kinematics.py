"""SO-101 の前方運動学（URDF ベース、ROS 非依存）。

base_link から gripper_frame_link（手先）までのチェーンを URDF から
組み立て、関節角度に対する手先位置と位置ヤコビアンを計算する。
関節の制限とリンク構成の正は URDF で、ここに数値は複製しない。
"""

import math
import xml.etree.ElementTree as ET

import numpy as np

BASE_LINK = 'base_link'
TCP_LINK = 'gripper_frame_link'


def _vec(text, default=(0.0, 0.0, 0.0)):
    if text is None:
        return np.array(default, dtype=float)
    return np.array([float(v) for v in text.split()], dtype=float)


def _origin_matrix(xyz, rpy):
    """URDF の origin（xyz + 固定軸 rpy）を同次変換にする。"""
    cr, sr = math.cos(rpy[0]), math.sin(rpy[0])
    cp, sp = math.cos(rpy[1]), math.sin(rpy[1])
    cy, sy = math.cos(rpy[2]), math.sin(rpy[2])
    rot = (np.array([[cy, -sy, 0.0], [sy, cy, 0.0], [0.0, 0.0, 1.0]])
           @ np.array([[cp, 0.0, sp], [0.0, 1.0, 0.0], [-sp, 0.0, cp]])
           @ np.array([[1.0, 0.0, 0.0], [0.0, cr, -sr], [0.0, sr, cr]]))
    mat = np.eye(4)
    mat[:3, :3] = rot
    mat[:3, 3] = xyz
    return mat


def _axis_rotation(axis, angle):
    """単位軸まわりの回転（Rodrigues の公式）。"""
    x, y, z = axis
    c, s = math.cos(angle), math.sin(angle)
    skew = np.array([[0.0, -z, y], [z, 0.0, -x], [-y, x, 0.0]])
    rot = np.eye(3) * c + s * skew + (1.0 - c) * np.outer(axis, axis)
    mat = np.eye(4)
    mat[:3, :3] = rot
    return mat


class _Segment:
    __slots__ = ('name', 'parent', 'revolute', 'origin', 'axis')

    def __init__(self, name, parent, revolute, origin, axis):
        self.name = name
        self.parent = parent
        self.revolute = revolute
        self.origin = origin
        self.axis = axis


class Chain:
    """base から手先までの関節チェーンと、URDF 全体の関節制限。"""

    def __init__(self, segments, limits):
        self._segments = segments
        # {関節名: (lower, upper)}。URDF の全 revolute 関節（gripper 含む）。
        self.limits = limits
        # チェーン内の revolute 関節（手先位置を決める並び）。
        self.joint_names = tuple(s.name for s in segments if s.revolute)

    def fk(self, q):
        """q: {関節名: 角度 [rad]}（無い関節は 0）。

        戻り値: (手先位置 (3,), [(関節原点 (3,), 回転軸 (3,)), ...])。
        関節フレームの列は self.joint_names と同じ並び。
        """
        t = np.eye(4)
        frames = []
        for seg in self._segments:
            t = t @ seg.origin
            if seg.revolute:
                frames.append((t[:3, 3].copy(), t[:3, :3] @ seg.axis))
                t = t @ _axis_rotation(seg.axis, q.get(seg.name, 0.0))
        return t[:3, 3].copy(), frames

    def tcp_position(self, q):
        return self.fk(q)[0]

    def jacobian(self, q):
        """位置ヤコビアン (3, 関節数)。列は self.joint_names の並び。"""
        tcp, frames = self.fk(q)
        jac = np.zeros((3, len(frames)))
        for i, (origin, axis) in enumerate(frames):
            jac[:, i] = np.cross(axis, tcp - origin)
        return jac


def load_chain(urdf_path):
    """URDF を読んで Chain を作る。"""
    root = ET.parse(urdf_path).getroot()
    by_child = {}
    limits = {}
    for joint in root.iter('joint'):
        jtype = joint.get('type')
        if jtype is None:
            # onshape-to-robot が関節要素の中に入れる同名の子要素は関節ではない。
            continue
        parent = joint.find('parent').get('link')
        child = joint.find('child').get('link')
        origin_el = joint.find('origin')
        xyz = _vec(origin_el.get('xyz') if origin_el is not None else None)
        rpy = _vec(origin_el.get('rpy') if origin_el is not None else None)
        axis_el = joint.find('axis')
        axis = _vec(axis_el.get('xyz') if axis_el is not None else None,
                    (0.0, 0.0, 1.0))
        norm = np.linalg.norm(axis)
        if norm > 0:
            axis = axis / norm
        limit_el = joint.find('limit')
        if jtype == 'revolute' and limit_el is not None:
            limits[joint.get('name')] = (float(limit_el.get('lower')),
                                         float(limit_el.get('upper')))
        by_child[child] = _Segment(
            joint.get('name') if jtype == 'revolute' else None,
            parent, jtype == 'revolute', _origin_matrix(xyz, rpy), axis)
    segments = []
    link = TCP_LINK
    while link != BASE_LINK:
        seg = by_child[link]
        segments.append(seg)
        link = seg.parent
    segments.reverse()
    return Chain(segments, limits)
