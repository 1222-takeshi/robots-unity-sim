"""バランスの状態量（重心・支持多角形・支持マージン）の定義と計算（ROS 非依存）。

作業 H-3。設計は設計メモ「4脚用・ヒューマノイド用
シミュレーション土台の設計」（2026-12-04）§6.2 と補足メモ
「ヒューマノイド層の設計補足メモ」（2026-12-04）§3・§6。

定義（いずれも base_link フレームで表す。base_link 自体の位置・姿勢は
入力に含めない＝関節角だけから決まる量として定義する）:

- 重心位置: H-1 の URDF（humanoid_description）の全リンクの inertial
  （質量と重心位置。URDF の inertial が正、補足 §3）を関節角で FK して
  base_link フレームへ写し、質量で加重平均した点 [m]。
- 足裏ポリゴン: 各 foot_link の collision box の底面矩形（H-1 で置き場を
  定めた足裏の面）。底面の4隅を base_link フレームの xy 平面へ投影した点列。
- 支持多角形: 両足裏ポリゴンの隅点すべての凸包（xy 平面）。
- 重心投影: 重心位置の (x, y)。
- 支持マージン: 重心投影と支持多角形の符号付き距離 [m]。多角形の内側
  なら正（各辺までの最短距離）、外側なら負（最短距離に負号）。支持領域が
  線分に退化する場合は絶対距離、1点の場合はその点までの距離に負号を
  付ける。mini-quadruped の `stability_check`（支持領域と胴体重心投影の
  距離）の符号規約を、点支持から面支持へ拡張する形で引き継ぐ。

支持マージンは参考指標であり、合否の物差しにはしない（4脚の
stability_check と同じ位置づけ。土台設計 §4.5、補足 §6）。

どの足が接地しているかの判定（接触判定）は本モジュールの範囲外とし、
支持多角形は定義どおり両足裏から構成する。転倒の検出方法・閾値も
設計上の判断事項のため、ここでは定めない（記録への接続は
docs/sim2real/recording_spec.md §4.5）。

質量・幾何は URDF の設計値であり実測値ではない（H-1 の URDF ヘッダ参照）。
"""
import math
import xml.etree.ElementTree as ET

# 足裏ポリゴンを持つリンク（H-1 の URDF の foot_link）。
FOOT_LINKS = ('left_foot_link', 'right_foot_link')

_IDENTITY = ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))


def _vec(text):
    if text is None:
        return (0.0, 0.0, 0.0)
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


def _rot_from_axis_angle(axis, angle):
    """軸まわりの回転（Rodrigues）。軸は正規化済みとする。"""
    x, y, z = axis
    c, s = math.cos(angle), math.sin(angle)
    t = 1.0 - c
    return (
        (t * x * x + c, t * x * y - s * z, t * x * z + s * y),
        (t * x * y + s * z, t * y * y + c, t * y * z - s * x),
        (t * x * z - s * y, t * y * z + s * x, t * z * z + c),
    )


def _mat_mul(a, b):
    return tuple(
        tuple(sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3))
        for i in range(3))


def _mat_vec(m, v):
    return tuple(sum(row[i] * v[i] for i in range(3)) for row in m)


def _add(a, b):
    return tuple(a[i] + b[i] for i in range(3))


def _cross(o, a, b):
    return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])


def _dist_pt_seg(p, a, b):
    dx, dy = b[0] - a[0], b[1] - a[1]
    len2 = dx * dx + dy * dy
    t = ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / len2 if len2 > 0 else 0.0
    t = max(0.0, min(1.0, t))
    ex, ey = a[0] + t * dx - p[0], a[1] + t * dy - p[1]
    return math.hypot(ex, ey)


def convex_hull(points):
    """xy 点列の凸包（反時計回り、始点の重複なし）。stability_check と同じ monotone chain。"""
    pts = sorted(set(points))
    if len(pts) <= 1:
        return pts
    lower, upper = [], []
    for p in pts:
        while len(lower) >= 2 and _cross(lower[-2], lower[-1], p) <= 0:
            lower.pop()
        lower.append(p)
    for p in reversed(pts):
        while len(upper) >= 2 and _cross(upper[-2], upper[-1], p) <= 0:
            upper.pop()
        upper.append(p)
    return lower[:-1] + upper[:-1]


def support_margin(point, polygon):
    """点と支持領域の符号付き距離 [m]。規約は stability_check と同じ。

    polygon は convex_hull の出力（反時計回り）を想定する。領域が無い
    場合は None、1点ならその点までの距離に負号、線分（2点）なら絶対距離、
    多角形なら内側で正・外側で負の最短辺距離。
    """
    if not polygon:
        return None
    if len(polygon) == 1:
        return -math.hypot(point[0] - polygon[0][0], point[1] - polygon[0][1])
    if len(polygon) == 2:
        return _dist_pt_seg(point, polygon[0], polygon[1])
    best = math.inf
    inside = True
    n = len(polygon)
    for i in range(n):
        a, b = polygon[i], polygon[(i + 1) % n]
        best = min(best, _dist_pt_seg(point, a, b))
        if _cross(a, b, point) < 0:
            inside = False
    return best if inside else -best


class Model:
    """URDF から読んだ機体モデル（リンクの inertial と関節ツリー、足裏 box）。"""

    def __init__(self, urdf_path):
        root = ET.parse(urdf_path).getroot()
        self.name = root.get('name')
        self.links = {}   # name -> {'mass', 'com', 'box'}（box は collision の (原点, 寸法)）
        for link in root.iter('link'):
            info = {'mass': None, 'com': (0.0, 0.0, 0.0), 'box': None}
            inertial = link.find('inertial')
            if inertial is not None:
                mass_el = inertial.find('mass')
                if mass_el is not None:
                    info['mass'] = float(mass_el.get('value'))
                origin = inertial.find('origin')
                if origin is not None:
                    info['com'] = _vec(origin.get('xyz'))
            collision = link.find('collision')
            if collision is not None:
                box = collision.find('geometry/box')
                if box is not None:
                    origin = collision.find('origin')
                    xyz = _vec(origin.get('xyz')) if origin is not None else (0.0, 0.0, 0.0)
                    info['box'] = (xyz, _vec(box.get('size')))
            self.links[link.get('name')] = info
        self.joints = {}  # child link -> joint dict
        for joint in root.iter('joint'):
            origin = joint.find('origin')
            axis_el = joint.find('axis')
            self.joints[joint.find('child').get('link')] = {
                'name': joint.get('name'),
                'type': joint.get('type'),
                'parent': joint.find('parent').get('link'),
                'xyz': _vec(origin.get('xyz')) if origin is not None else (0.0, 0.0, 0.0),
                'rpy': _vec(origin.get('rpy')) if origin is not None else (0.0, 0.0, 0.0),
                'axis': _vec(axis_el.get('xyz')) if axis_el is not None else (1.0, 0.0, 0.0),
            }
        children = set(self.joints)
        roots = [name for name in self.links if name not in children]
        if len(roots) != 1:
            raise ValueError(f'URDF のルートリンクが1つに定まりません: {roots}')
        self.root = roots[0]

    def link_transforms(self, joint_positions):
        """関節角（{関節名: rad}、無い関節は 0）から各リンクの (回転, 位置) を返す。

        位置・回転はルートリンク（base_link）フレーム基準。関節の変換は
        URDF の規約どおり origin（xyz・rpy）の後に軸まわりの回転を掛ける。
        """
        transforms = {self.root: (_IDENTITY, (0.0, 0.0, 0.0))}
        pending = dict(self.joints)
        while pending:
            progressed = False
            for child, joint in list(pending.items()):
                if joint['parent'] not in transforms:
                    continue
                prot, ppos = transforms[joint['parent']]
                rot = _mat_mul(prot, _rot_from_rpy(joint['rpy']))
                if joint['type'] in ('revolute', 'continuous'):
                    angle = joint_positions.get(joint['name'], 0.0)
                    rot = _mat_mul(rot, _rot_from_axis_angle(joint['axis'], angle))
                pos = _add(ppos, _mat_vec(prot, joint['xyz']))
                transforms[child] = (rot, pos)
                del pending[child]
                progressed = True
            if not progressed:
                raise ValueError('関節ツリーをたどり切れません（親リンクが未解決）')
        return transforms

    def total_mass(self):
        return sum(info['mass'] for info in self.links.values() if info['mass'])

    def center_of_mass(self, joint_positions):
        """重心位置 (x, y, z) [m]（base_link フレーム）。inertial の無いリンクは質量 0 として扱う。"""
        transforms = self.link_transforms(joint_positions)
        total = 0.0
        moment = [0.0, 0.0, 0.0]
        for name, info in self.links.items():
            if not info['mass']:
                continue
            rot, pos = transforms[name]
            com = _add(pos, _mat_vec(rot, info['com']))
            total += info['mass']
            for i in range(3):
                moment[i] += info['mass'] * com[i]
        if total <= 0:
            raise ValueError('質量を持つリンクがありません')
        return tuple(m / total for m in moment)

    def sole_polygon(self, foot_link, joint_positions):
        """足裏ポリゴンの隅点 [(x, y), ...]（base_link フレームの xy への投影）。

        foot_link の collision box の底面矩形の4隅。H-1 で定めた足裏の面の
        置き場（box の底面）から取る。
        """
        info = self.links[foot_link]
        if info['box'] is None:
            raise ValueError(f'{foot_link} に collision box がありません')
        (ox, oy, oz), (sx, sy, sz) = info['box']
        rot, pos = self.link_transforms(joint_positions)[foot_link]
        corners = []
        for dx in (-sx / 2.0, sx / 2.0):
            for dy in (-sy / 2.0, sy / 2.0):
                world = _add(pos, _mat_vec(rot, (ox + dx, oy + dy, oz - sz / 2.0)))
                corners.append((world[0], world[1]))
        return corners

    def support_polygon(self, joint_positions, feet=FOOT_LINKS):
        """支持多角形: 指定した足の足裏ポリゴンの隅点すべての凸包。"""
        points = []
        for foot in feet:
            points.extend(self.sole_polygon(foot, joint_positions))
        return convex_hull(points)

    def balance_state(self, joint_positions, feet=FOOT_LINKS):
        """状態量一式を dict で返す（記録項目の形。docs/sim2real/recording_spec.md §4.5）。

        com: 重心位置 (x, y, z) [m]、com_projection: 重心投影 (x, y) [m]、
        support_polygon: 支持多角形の頂点 [(x, y), ...]、
        support_margin_m: 支持マージン [m]（参考指標。合否には使わない）。
        """
        com = self.center_of_mass(joint_positions)
        polygon = self.support_polygon(joint_positions, feet)
        return {
            'com': com,
            'com_projection': (com[0], com[1]),
            'support_polygon': polygon,
            'support_margin_m': support_margin((com[0], com[1]), polygon),
        }


def load_model(urdf_path):
    return Model(urdf_path)
