#!/usr/bin/env python3
"""quadruped（mini-quadruped 幾何）の干渉検査: CAD 側 assembly_check.py の sim 側版。

使い方:
    check_quadruped_interference.py [--urdf PATH] [--gait-params PATH]

mini-quadruped の CAD 側にある組立干渉検査（cad/assembly_check.py）の検査項目を、
sim 側のモデル（quadruped_description の URDF）へ掛ける。検査項目と閾値は
CAD 側の定義のまま変えない:

  1. 足先配置: トロット周期の各姿勢で、URDF の FK による足先位置が歩容軌跡の
     期待位置と一致すること（x / z の最大誤差が 1.0 mm 未満。CAD 側は周期の
     先頭姿勢で見ているが、本ツールは全姿勢で見て脚ごとの最大値を出す。
     閾値は同じ）。
  2. 干渉: 脚リンクとデッキ、異なる脚のリンク同士について、collision 箱の
     重なり体積が 1 mm^3 を超えたら干渉とする。同一脚の上下リンク同士は
     CAD 側の同一脚除外（ボルト締結）に対応づけて対象外。

歩容範囲の与え方（の設計決定）:
  - 歩容パラメータは歩容ノード（quadruped_gait）と読み元を共有する
    （quadruped_gait.params の優先順位のうち、コード既定値 ←
    config/gait_params.yaml までのファイル読みの部分。本ツールは ROS を
    使わないため、ノード起動時の ROS パラメータ上書きには追随しない。
    検査はファイル時点の歩容範囲を見る）。足先軌跡と IK は歩容ノードの
    モジュール（quadruped_gait.gait / leg_ik）をそのまま使う。検査側に
    歩容パラメータや軌跡・IK の写しを持たないため、歩容ノード側の値が
    変われば検査も同じ範囲を見る。関節角への変換は URDF の規約
    （q_hip_pitch = -a1、q_knee = -a2）に従う
    （gait_node.joint_positions_for_phase と同じ変換。gait_node は rclpy
    依存のため、ノードが内部で使う leg_joint_angles とこの規約で等価に
    構成する）。
  - 周期のサンプル数は CAD 側の検査定義に合わせて 16 姿勢とする。歩容ノードの
    steps_per_cycle（既定 40）は歩容生成の分解能であり、検査の定義とは分ける。
  - 姿勢の範囲: 合否の対象は CAD 側の定義に合わせた直進トロット周期
    （16 姿勢）とゼロ姿勢とする。あわせて、歩容ノードが実際に出す範囲の
    参考計測として、中立姿勢（静止時にノードが出す姿勢。
    gait_node.neutral_positions と同じ構成）と旋回の両端
    （turn = -1 / +1。左右の stride が 0 倍〜2 倍になる）の姿勢でも干渉を
    測って出力に残す（合否には含めない。旋回端を合否の対象に含めるかは
    assembly_check 相当の物差しを超えるため、本ツールでは扱わない）。
  - 幾何（関節原点・collision 形状）は URDF を正とする。Unity の生成モデル
    （Q-7）は URDF から生成され、生成モデルの BoxCollider 形状が URDF と
    一致することは Unity 側の EditMode テスト（QuadrupedGeometryTests）で
    固定する。

CAD 側との対象範囲の差:
  - URDF にはサーボ・ブラケットの形状がないため、干渉の対象はデッキ
    （root リンク）と各脚の上下リンクの collision 箱に限る（CAD 側は
    ブラケット・サーボダミーを含む実形状で見ている）。足リンクなど他の
    リンクに collision があっても本ツールの対象には含めない。
  - デッキは CAD 側では上下 2 枚の板だが、URDF では積層を 1 つの箱で表す。
    URDF 側の箱は隙間を埋める分だけ保守側に出る。
  - リンク軸間距離が L1 / L2 と一致することの項目は、Q-1 の
    quadruped_description/test/test_urdf_geometry.py が既に URDF へ掛けて
    いるため、本ツールでは重ねない。

重なり体積の計算: このモデルの関節軸はすべて +y で、箱の姿勢は y 軸まわりの
回転に限られるため、体積は y 方向の重なり長 × xz 平面での矩形同士の重なり
面積で厳密に求まる。y 軸まわりでない姿勢の箱が現れたら入力エラーにする
（対象外のモデルを黙って近似しない）。

終了コードは、合格が 0、検査で落ちたら 1、入力エラーが 2。
"""
import argparse
import copy
import math
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

import yaml

REPO_ROOT = Path(__file__).resolve().parents[2]
GAIT_PACKAGE_DIR = REPO_ROOT / 'ros2_ws' / 'src' / 'quadruped_gait'
sys.path.insert(0, str(GAIT_PACKAGE_DIR))

from quadruped_gait import params as gait_params  # noqa: E402
from quadruped_gait.gait import Leg, foot_position, leg_joint_angles  # noqa: E402
from quadruped_gait.leg_ik import inverse_kinematics  # noqa: E402

DEFAULT_URDF = (REPO_ROOT / 'ros2_ws' / 'src' / 'quadruped_description'
                / 'urdf' / 'quadruped.urdf')
DEFAULT_GAIT_PARAMS = GAIT_PACKAGE_DIR / 'config' / 'gait_params.yaml'

LEGS = ('fl', 'fr', 'rl', 'rr')
POSE_COUNT = 16             # cad/assembly_check.py のサンプル姿勢数
REFERENCE_TURNS = (1.0, -1.0)  # 参考計測で使う旋回の両端（合否に含めない）
PLACEMENT_TOL_MM = 1.0      # cad/assembly_check.py の足先配置の閾値 [mm]
INTERFERENCE_VOL_MM3 = 1.0  # cad/assembly_check.py の干渉の閾値 [mm^3]

_IDENTITY = ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))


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


def _rot_about_axis(axis, angle):
    """単位化した軸まわりの回転行列（Rodrigues）。"""
    x, y, z = axis
    n = math.sqrt(x * x + y * y + z * z)
    if n == 0.0:
        raise ValueError('関節軸がゼロベクトルです')
    x, y, z = x / n, y / n, z / n
    c, s = math.cos(angle), math.sin(angle)
    d = 1.0 - c
    return (
        (c + x * x * d, x * y * d - z * s, x * z * d + y * s),
        (y * x * d + z * s, c + y * y * d, y * z * d - x * s),
        (z * x * d - y * s, z * y * d + x * s, c + z * z * d),
    )


def _mat_vec(m, v):
    return tuple(sum(row[i] * v[i] for i in range(3)) for row in m)


def _mat_mul(a, b):
    return tuple(
        tuple(sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3))
        for i in range(3))


def _add(a, b):
    return tuple(a[i] + b[i] for i in range(3))


class UrdfModel:
    """URDF の関節ツリーと collision 箱（box のみ）を読む。"""

    def __init__(self, path):
        root = ET.parse(path).getroot()
        self.name = root.get('name')
        self.link_boxes = {}  # link 名 -> [(xyz, rpy, size)]（m、リンク座標系）
        for link in root.iter('link'):
            boxes = []
            for col in link.findall('collision'):
                geom = col.find('geometry')
                box = geom.find('box') if geom is not None else None
                if box is None:
                    raise ValueError(
                        f"link {link.get('name')}: box でない collision 形状は"
                        '対象外です')
                origin = col.find('origin')
                xyz = (_vec(origin.get('xyz', '0 0 0'))
                       if origin is not None else (0.0, 0.0, 0.0))
                rpy = (_vec(origin.get('rpy', '0 0 0'))
                       if origin is not None else (0.0, 0.0, 0.0))
                boxes.append((xyz, rpy, _vec(box.get('size'))))
            self.link_boxes[link.get('name')] = boxes
        self.joints = {}       # child link -> joint dict
        self.joint_by_name = {}
        children = set()
        for joint in root.iter('joint'):
            jtype = joint.get('type')
            if jtype not in ('revolute', 'continuous', 'fixed'):
                raise ValueError(
                    f"joint {joint.get('name')}: 型 {jtype} は対象外です")
            origin = joint.find('origin')
            xyz = (_vec(origin.get('xyz', '0 0 0'))
                   if origin is not None else (0.0, 0.0, 0.0))
            rpy = (_vec(origin.get('rpy', '0 0 0'))
                   if origin is not None else (0.0, 0.0, 0.0))
            axis_el = joint.find('axis')
            axis = (_vec(axis_el.get('xyz'))
                    if axis_el is not None else (1.0, 0.0, 0.0))
            child = joint.find('child').get('link')
            entry = {
                'name': joint.get('name'),
                'type': jtype,
                'parent': joint.find('parent').get('link'),
                'child': child,
                'xyz': xyz,
                'rpy': rpy,
                'axis': axis,
            }
            self.joints[child] = entry
            self.joint_by_name[entry['name']] = entry
            children.add(child)
        roots = [name for name in self.link_boxes if name not in children]
        if len(roots) != 1:
            raise ValueError(f'ルートリンクが 1 つに定まりません: {roots}')
        self.root_link = roots[0]

    def link_world(self, link, positions):
        """関節角（関節名 -> rad）でのリンクフレームの (回転, 位置) [m]。"""
        chain = []
        cur = link
        while cur in self.joints:
            chain.append(self.joints[cur])
            cur = self.joints[cur]['parent']
        rot = _IDENTITY
        pos = (0.0, 0.0, 0.0)
        for joint in reversed(chain):
            pos = _add(pos, _mat_vec(rot, joint['xyz']))
            rot = _mat_mul(rot, _rot_from_rpy(joint['rpy']))
            if joint['type'] in ('revolute', 'continuous'):
                q = positions.get(joint['name'], 0.0)
                rot = _mat_mul(rot, _rot_about_axis(joint['axis'], q))
        return rot, pos

    def world_boxes(self, positions):
        """全リンクの collision 箱を基準フレームへ置く。

        戻り値は link 名 -> [(中心 [mm], 回転, サイズ [mm])]。
        """
        out = {}
        for link, boxes in self.link_boxes.items():
            if not boxes:
                continue
            rot, pos = self.link_world(link, positions)
            placed = []
            for xyz, rpy, size in boxes:
                center = _add(pos, _mat_vec(rot, xyz))
                box_rot = _mat_mul(rot, _rot_from_rpy(rpy))
                placed.append((tuple(v * 1000.0 for v in center), box_rot,
                               tuple(v * 1000.0 for v in size)))
            out[link] = placed
        return out


def _rect_corners_xz(center, rot, size):
    """箱の xz 平面への射影（矩形）の頂点。反時計回り。"""
    cx, _, cz = center
    sx, _, sz = size
    pts = []
    for lx, lz in ((-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)):
        ox, oz = lx * sx / 2.0, lz * sz / 2.0
        pts.append((cx + rot[0][0] * ox + rot[0][2] * oz,
                    cz + rot[2][0] * ox + rot[2][2] * oz))
    return pts


def _clip_polygon(subject, clip):
    """凸多角形 clip（反時計回り）で subject を切り取る（Sutherland–Hodgman）。"""
    def cross_edge(a, b, p):
        return ((b[0] - a[0]) * (p[1] - a[1])
                - (b[1] - a[1]) * (p[0] - a[0]))

    out = subject
    for i in range(len(clip)):
        a = clip[i]
        b = clip[(i + 1) % len(clip)]
        if not out:
            break
        inp = out
        out = []
        prev = inp[-1]
        prev_d = cross_edge(a, b, prev)
        for cur in inp:
            cur_d = cross_edge(a, b, cur)
            if cur_d >= 0.0:
                if prev_d < 0.0:
                    t = prev_d / (prev_d - cur_d)
                    out.append((prev[0] + t * (cur[0] - prev[0]),
                                prev[1] + t * (cur[1] - prev[1])))
                out.append(cur)
            elif prev_d >= 0.0:
                t = prev_d / (prev_d - cur_d)
                out.append((prev[0] + t * (cur[0] - prev[0]),
                            prev[1] + t * (cur[1] - prev[1])))
            prev, prev_d = cur, cur_d
    return out


def _polygon_area(pts):
    s = 0.0
    for i in range(len(pts)):
        x1, y1 = pts[i]
        x2, y2 = pts[(i + 1) % len(pts)]
        s += x1 * y2 - x2 * y1
    return abs(s) / 2.0


def box_overlap_volume_mm3(a, b):
    """2 つの箱の重なり体積 [mm^3]。

    a / b は (中心 [mm], 回転, サイズ [mm])。姿勢は y 軸まわりの回転に
    限る（モジュールの冒頭参照）。それ以外は ValueError。
    """
    (ca, ra, sa), (cb, rb, sb) = a, b
    for r in (ra, rb):
        if (abs(r[0][1]) > 1e-9 or abs(r[1][0]) > 1e-9
                or abs(r[1][2]) > 1e-9 or abs(r[2][1]) > 1e-9
                or abs(r[1][1] - 1.0) > 1e-9):
            raise ValueError('y 軸まわりでない姿勢の箱は対象外です')
    y_overlap = (min(ca[1] + sa[1] / 2.0, cb[1] + sb[1] / 2.0)
                 - max(ca[1] - sa[1] / 2.0, cb[1] - sb[1] / 2.0))
    if y_overlap <= 0.0:
        return 0.0
    poly = _clip_polygon(_rect_corners_xz(ca, ra, sa),
                         _rect_corners_xz(cb, rb, sb))
    if len(poly) < 3:
        return 0.0
    return y_overlap * _polygon_area(poly)


def positions_for_phase(cfg, phase):
    """位相 -> URDF 規約の関節角（関節名 -> rad）。歩容ノードと同じ変換。"""
    positions = {}
    for j, leg in enumerate(LEGS):
        a1_deg, a2_deg = leg_joint_angles(
            phase + cfg.phase_offset[j], cfg, Leg(j))
        positions[f'{leg}_hip_pitch'] = -math.radians(a1_deg)
        positions[f'{leg}_knee'] = -math.radians(a2_deg)
    return positions


def neutral_positions(cfg):
    """中立姿勢（全脚の足先が股の真下）の関節角（関節名 -> rad）。

    gait_node.neutral_positions と同じ構成（gait_node は rclpy 依存のため、
    ここでは leg_ik の IK で等価に組む）。
    """
    a1, a2 = inverse_kinematics(0.0, cfg.hip_height, cfg.geo, cfg.elbow_sign)
    positions = {}
    for leg in LEGS:
        positions[f'{leg}_hip_pitch'] = -a1
        positions[f'{leg}_knee'] = -a2
    return positions


def cfg_with_turn(cfg, turn):
    """旋回量だけを差し替えた歩容パラメータの写しを返す。"""
    variant = copy.copy(cfg)
    variant.turn = turn
    return variant


def pose_overlaps(model, positions, upper_link, lower_link):
    """1 姿勢での重なり（閾値を超えた組 -> 体積）を返す。"""
    boxes = model.world_boxes(positions)
    leg_parts = []
    for leg in LEGS:
        for link in (upper_link[leg], lower_link[leg]):
            for box in boxes.get(link, []):
                leg_parts.append((link, leg, box))
    worst = {}
    for link, leg, box in leg_parts:
        for deck_box in boxes.get(model.root_link, []):
            v = box_overlap_volume_mm3(box, deck_box)
            if v > INTERFERENCE_VOL_MM3:
                key = (link, 'deck')
                worst[key] = max(v, worst.get(key, 0.0))
        for link2, leg2, box2 in leg_parts:
            if leg2 == leg:
                continue  # 同一脚は CAD 側の除外に対応づけて対象外
            v = box_overlap_volume_mm3(box, box2)
            if v > INTERFERENCE_VOL_MM3:
                key = tuple(sorted((link, link2)))
                worst[key] = max(v, worst.get(key, 0.0))
    return worst


class Checker:
    def __init__(self):
        self.failures = 0

    def check(self, ok, label):
        print(f"{'OK  ' if ok else 'NG  '}{label}")
        if not ok:
            self.failures += 1


def run(urdf_path, gait_params_path):
    cfg = gait_params.load_config_file(str(gait_params_path))
    model = UrdfModel(urdf_path)

    # 脚ごとのリンクの対応（関節名から引く。URDF の構造が前提と違う場合は
    # 入力エラーとして止める）。
    upper_link = {}
    lower_link = {}
    foot_link = {}
    hip_pos = {}
    for leg in LEGS:
        hip = model.joint_by_name.get(f'{leg}_hip_pitch')
        knee = model.joint_by_name.get(f'{leg}_knee')
        if hip is None or knee is None:
            raise ValueError(f'脚 {leg} の関節が URDF にありません')
        upper_link[leg] = hip['child']
        lower_link[leg] = knee['child']
        if knee['parent'] != upper_link[leg]:
            raise ValueError(f'脚 {leg} の膝関節の親が上リンクではありません')
        foot = None
        for entry in model.joints.values():
            if entry['parent'] == lower_link[leg] and entry['type'] == 'fixed':
                foot = entry['child']
        if foot is None:
            raise ValueError(f'脚 {leg} の足リンクが URDF にありません')
        foot_link[leg] = foot
        hip_pos[leg] = model.link_world(upper_link[leg], {})[1]

    print(f'Model: {urdf_path} (robot "{model.name}")')
    print(f'Gait params: {gait_params_path} '
          f'(hip_height={cfg.hip_height} mm, stride={cfg.stride} mm, '
          f'step_height={cfg.step_height} mm, duty={cfg.duty}, '
          f'phase_offset={cfg.phase_offset}, L1={cfg.geo.l1} mm, '
          f'L2={cfg.geo.l2} mm, elbow_sign={cfg.elbow_sign})')
    print(f'Poses (judged): zero + {POSE_COUNT} trot cycle samples; '
          f'reference (not judged): neutral + trot cycles at turn '
          f'{REFERENCE_TURNS}; '
          f'thresholds: foot placement < {PLACEMENT_TOL_MM} mm, '
          f'interference > {INTERFERENCE_VOL_MM3} mm^3')

    checker = Checker()

    # 1) 足先配置（全姿勢で見て脚ごとの最大値）。
    max_err = {leg: 0.0 for leg in LEGS}
    for step in range(POSE_COUNT):
        phase = step / POSE_COUNT
        positions = positions_for_phase(cfg, phase)
        for j, leg in enumerate(LEGS):
            x_mm, z_mm = foot_position(
                phase + cfg.phase_offset[j], cfg, Leg(j))
            expect_x = hip_pos[leg][0] * 1000.0 + x_mm
            expect_z = hip_pos[leg][2] * 1000.0 - z_mm
            foot = model.link_world(foot_link[leg], positions)[1]
            err = max(abs(foot[0] * 1000.0 - expect_x),
                      abs(foot[2] * 1000.0 - expect_z))
            max_err[leg] = max(max_err[leg], err)
    for j, leg in enumerate(LEGS):
        checker.check(
            max_err[leg] < PLACEMENT_TOL_MM,
            f'leg {j} foot placement err {max_err[leg]:.2f} mm '
            f'(max over {POSE_COUNT} poses)')

    # 2) 干渉（ゼロ姿勢 + 周期の全姿勢。CAD 側の定義の範囲）。
    pose_list = [{}] + [positions_for_phase(cfg, step / POSE_COUNT)
                        for step in range(POSE_COUNT)]
    worst = {}
    for positions in pose_list:
        for key, v in pose_overlaps(model, positions, upper_link,
                                    lower_link).items():
            worst[key] = max(v, worst.get(key, 0.0))
    for key, v in sorted(worst.items(), key=str):
        checker.check(False, f'interference {key}: {v:.0f} mm^3')
    checker.check(
        not worst,
        'no leg/deck or leg/leg interference over the trot cycle '
        f'({POSE_COUNT} poses + zero pose, worst list has '
        f'{len(worst)} entries)')

    # 3) 参考計測（合否に含めない）: 中立姿勢と旋回両端の姿勢での干渉。
    ref_poses = [('neutral', neutral_positions(cfg))]
    for turn in REFERENCE_TURNS:
        cfg_t = cfg_with_turn(cfg, turn)
        for step in range(POSE_COUNT):
            ref_poses.append((f'turn={turn:+.0f}',
                              positions_for_phase(cfg_t, step / POSE_COUNT)))
    ref_worst = {}
    for label, positions in ref_poses:
        for key, v in pose_overlaps(model, positions, upper_link,
                                    lower_link).items():
            ref_key = (label, key)
            ref_worst[ref_key] = max(v, ref_worst.get(ref_key, 0.0))
    if ref_worst:
        for (label, key), v in sorted(ref_worst.items(), key=str):
            print(f'REF {label}: overlap {key}: {v:.0f} mm^3 '
                  '(reference only, not judged)')
    else:
        print('REF neutral + turn poses: no overlap over '
              f'{INTERFERENCE_VOL_MM3} mm^3 (reference only, not judged)')
    return checker.failures


def main(argv=None):
    parser = argparse.ArgumentParser(
        description='quadruped の干渉検査（CAD 側 assembly_check.py の '
                    'sim 側版）')
    parser.add_argument('--urdf', type=Path, default=DEFAULT_URDF,
                        help='検査対象の URDF（既定: quadruped_description の'
                             ' quadruped.urdf）')
    parser.add_argument('--gait-params', type=Path,
                        default=DEFAULT_GAIT_PARAMS,
                        help='歩容パラメータの YAML（既定: quadruped_gait の'
                             ' config/gait_params.yaml）')
    args = parser.parse_args(argv)
    try:
        failures = run(args.urdf, args.gait_params)
    except (OSError, ValueError, yaml.YAMLError, ET.ParseError) as e:
        print(f'入力エラー: {e}', file=sys.stderr)
        return 2
    print(f"Result: {'ALL PASS' if failures == 0 else f'{failures} FAILURES'}")
    return 1 if failures else 0


if __name__ == '__main__':
    sys.exit(main())
