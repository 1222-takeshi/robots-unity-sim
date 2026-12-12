"""個体プロファイル（docs/sim2real/parameter_profiles.md）の解決（ROS 非依存）。

プロファイルは ROS 2 パラメータ YAML の形で、層は
コード既定値 < 型式既定ファイル < 個体プロファイル の順で重ねる（後が勝つ）。
本モジュールはファイルからの解決・検証と、解決済み有効値の正規化ダンプ／
ハッシュを担当する。検証の流儀は既存機種（DiffDrive / SO-101 / quadruped）の
profile.py と揃え、新しい基準は作らない。構造は Q-2（quadruped）に倣う。

humanoid のプロファイルが持つのは rad / SI の世界の量（脚・上半身の幾何、
リンク質量、関節ごとの drive 特性、サーボ指令特性、IMU 取り付け位置）だけ。
較正に属する量（関節ごとの direction / offset / min・max）は較正ファイル側に
分ける原則を維持し、ここには複製しない（設計メモ「4脚用・ヒューマノイド用
シミュレーション土台の設計」§4.3、SO-101 の §6.3 の原則どおり）。

実機プロジェクトはまだないため、値はすべて設計値であり実測値ではない。
幾何と質量配分の出典は H-1 の URDF（humanoid_description）で、質量は URDF の
inertial を正とし、本モジュールのコード既定値はその写しとして
型式既定プロファイル（profiles/humanoid/default.yaml）と同値に置く
（補足メモ「ヒューマノイド層の設計補足メモ」§3）。drive / servo は対象機が
未定のため名目値の仮値で、型式既定ファイル側に仮値であることと出典を
明記している。
"""
import hashlib
import math

import yaml

ROBOT_NAME = 'humanoid'
SCHEMA_VERSION = 1

# 側と関節の並びは URDF（humanoid_description）と同一のものを使う。
SIDES = ('left', 'right')
LEG_JOINTS = ('hip_yaw', 'hip_roll', 'hip_pitch', 'knee_pitch',
              'ankle_pitch', 'ankle_roll')
WAIST_JOINTS = ('waist_yaw', 'waist_pitch')
ARM_JOINTS = ('shoulder_pitch', 'shoulder_roll', 'shoulder_yaw',
              'elbow_pitch', 'wrist_pitch', 'wrist_roll')
HEAD_JOINTS = ('neck_yaw', 'neck_pitch')

# drive のコード既定値。ヒューマノイドの Unity 資産はまだないため、
# stiffness / damping / joint_friction / angular_damping は SO-101 型式既定の
# 名目値を出発点の仮値として流用する（quadruped と同じ流用）。
# force_limit_nm だけは関節ごとに異なり、URDF の limit effort（設計値の
# 包絡）と同値に置く。
_DRIVE_BASE = {'stiffness': 10000.0, 'damping': 100.0,
               'joint_friction': 0.05, 'angular_damping': 0.05, 'sign': 1}
_DRIVE_KEYS = ('stiffness', 'damping', 'force_limit_nm',
               'joint_friction', 'angular_damping', 'sign')
_FORCE_LIMIT_NM = {
    'hip_yaw': 40.0, 'hip_roll': 40.0, 'hip_pitch': 45.0,
    'knee_pitch': 45.0, 'ankle_pitch': 15.0, 'ankle_roll': 12.0,
    'waist_yaw': 30.0, 'waist_pitch': 30.0,
    'shoulder_pitch': 12.0, 'shoulder_roll': 12.0, 'shoulder_yaw': 8.0,
    'elbow_pitch': 10.0, 'wrist_pitch': 4.0, 'wrist_roll': 3.0,
    'neck_yaw': 3.0, 'neck_pitch': 3.0,
}

# サーボ指令特性（rad の世界）のコード既定値。goal_speed は各節の関節の
# URDF velocity 包絡の代表値（設計値）。goal_acc は goal_speed へ 0.1 s で
# 到達する応答を仮定した仮値（quadruped と同じ仮定）。
_SERVO_BY_SECTION = {'legs': {'goal_speed': 3.0, 'goal_acc': 30.0},
                     'waist': {'goal_speed': 2.5, 'goal_acc': 25.0},
                     'arms': {'goal_speed': 4.0, 'goal_acc': 40.0},
                     'head': {'goal_speed': 3.0, 'goal_acc': 30.0}}

# リンク質量 [kg] のコード既定値（URDF の inertial の写し）。
_LEG_MASS = {'hip_yaw_kg': 0.4, 'hip_roll_kg': 0.4, 'thigh_kg': 2.4,
             'shank_kg': 1.5, 'ankle_pitch_kg': 0.25, 'foot_kg': 0.7}
_ARM_MASS = {'shoulder_pitch_kg': 0.3, 'shoulder_roll_kg': 0.3,
             'upper_arm_kg': 1.3, 'forearm_kg': 0.9, 'wrist_pitch_kg': 0.2,
             'hand_kg': 0.35}


def _drive_defaults(prefix, joints, defaults):
    for joint in joints:
        for key in _DRIVE_KEYS:
            if key == 'force_limit_nm':
                defaults[f'{prefix}.{joint}.{key}'] = _FORCE_LIMIT_NM[joint]
            else:
                defaults[f'{prefix}.{joint}.{key}'] = _DRIVE_BASE[key]


def _servo_defaults(prefix, section, defaults):
    defaults[f'{prefix}.goal_speed'] = _SERVO_BY_SECTION[section]['goal_speed']
    defaults[f'{prefix}.goal_acc'] = _SERVO_BY_SECTION[section]['goal_acc']


# drive を持つ節と、その節の関節の対応（検証と整数キーの導出で共用する）。
_DRIVE_SECTIONS = (
    [(f'legs.{side}.drive', LEG_JOINTS) for side in SIDES]
    + [('upper_body.waist.drive', WAIST_JOINTS)]
    + [(f'upper_body.arms.{side}.drive', ARM_JOINTS) for side in SIDES]
    + [('upper_body.head.drive', HEAD_JOINTS)])
_SERVO_PREFIXES = (
    [f'legs.{side}.servo' for side in SIDES]
    + ['upper_body.waist.servo']
    + [f'upper_body.arms.{side}.servo' for side in SIDES]
    + ['upper_body.head.servo'])


# schema の葉キーとコード既定値（正規化ダンプの並び順を兼ねる）。
DEFAULTS = {
    'profile.robot': 'humanoid',
    'profile.unit': 'default',
    'profile.schema_version': 1,
    'body.mass_kg': 4.0,
    'body.hip_positions.left_y_m': 0.095,
    'body.hip_positions.right_y_m': -0.095,
    'body.hip_positions.z_m': -0.020,
}
for _side in SIDES:
    _leg = f'legs.{_side}'
    DEFAULTS[f'{_leg}.geometry.thigh_m'] = 0.28
    DEFAULTS[f'{_leg}.geometry.shank_m'] = 0.28
    DEFAULTS[f'{_leg}.geometry.sole_drop_m'] = 0.06
    DEFAULTS[f'{_leg}.geometry.foot_length_m'] = 0.23
    DEFAULTS[f'{_leg}.geometry.foot_width_m'] = 0.095
    for _key, _value in _LEG_MASS.items():
        DEFAULTS[f'{_leg}.mass.{_key}'] = _value
    _drive_defaults(f'{_leg}.drive', LEG_JOINTS, DEFAULTS)
    _servo_defaults(f'{_leg}.servo', 'legs', DEFAULTS)
DEFAULTS['upper_body.waist.mass.waist_yaw_kg'] = 0.8
DEFAULTS['upper_body.waist.mass.torso_kg'] = 9.0
_drive_defaults('upper_body.waist.drive', WAIST_JOINTS, DEFAULTS)
_servo_defaults('upper_body.waist.servo', 'waist', DEFAULTS)
for _side in SIDES:
    _arm = f'upper_body.arms.{_side}'
    DEFAULTS[f'{_arm}.geometry.shoulder_y_m'] = 0.20 if _side == 'left' else -0.20
    DEFAULTS[f'{_arm}.geometry.shoulder_z_m'] = 0.34
    DEFAULTS[f'{_arm}.geometry.upper_arm_m'] = 0.26
    DEFAULTS[f'{_arm}.geometry.forearm_m'] = 0.24
    for _key, _value in _ARM_MASS.items():
        DEFAULTS[f'{_arm}.mass.{_key}'] = _value
    _drive_defaults(f'{_arm}.drive', ARM_JOINTS, DEFAULTS)
    _servo_defaults(f'{_arm}.servo', 'arms', DEFAULTS)
DEFAULTS['upper_body.head.mass.neck_kg'] = 0.3
DEFAULTS['upper_body.head.mass.head_kg'] = 2.4
_drive_defaults('upper_body.head.drive', HEAD_JOINTS, DEFAULTS)
_servo_defaults('upper_body.head.servo', 'head', DEFAULTS)
DEFAULTS['imu.mount.forward_m'] = 0.0
DEFAULTS['imu.mount.side_m'] = 0.0
DEFAULTS['imu.mount.up_m'] = 0.0

_INT_KEYS = tuple(
    ['profile.schema_version']
    + [f'{prefix}.{joint}.sign'
       for prefix, joints in _DRIVE_SECTIONS for joint in joints])
_STR_KEYS = ('profile.robot', 'profile.unit')

_MASS_KEYS = tuple(key for key in DEFAULTS if '.mass.' in key
                   or key == 'body.mass_kg')
_GEOMETRY_KEYS = tuple(key for key in DEFAULTS if '.geometry.' in key)


class ProfileError(ValueError):
    """プロファイルの形式・値が不正。"""


def load_file(path):
    """プロファイル YAML を読み、トップレベルの辞書を返す。"""
    with open(path, encoding='utf-8') as f:
        root = yaml.safe_load(f)
    if not isinstance(root, dict):
        raise ProfileError(f'プロファイルの形式が不正です: {path}')
    return root


def parameters_of(root):
    """トップレベルのノード名（/**）の下の ros__parameters を辿る。"""
    for value in root.values():
        if isinstance(value, dict) and isinstance(value.get('ros__parameters'), dict):
            return value['ros__parameters']
    raise ProfileError('ros__parameters が見つかりません（ROS 2 パラメータ YAML の形が必要です）')


def _flatten(node, prefix, out):
    for key, value in node.items():
        path = f'{prefix}.{key}' if prefix else str(key)
        if isinstance(value, dict):
            _flatten(value, path, out)
        else:
            out[path] = value


def _as_float(key, value):
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ProfileError(f'{key} が有限な数値ではありません: {value!r}')
    value = float(value)
    if not math.isfinite(value):
        raise ProfileError(f'{key} が有限な数値ではありません: {value!r}')
    return value


def _as_int(key, value):
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ProfileError(f'{key} が整数ではありません: {value!r}')
    if isinstance(value, float) and (not math.isfinite(value) or value != int(value)):
        raise ProfileError(f'{key} が整数ではありません: {value!r}')
    return int(value)


def _apply_layer(resolved, root, warnings):
    params = parameters_of(root)
    flat = {}
    _flatten(params, '', flat)
    # profile 節は必須（設計 §4）。robot と schema_version で読み手との取り違えを防ぐ。
    # 各層に robot / unit / schema_version の3つが揃っていることも要求する
    # （既存機種のローダと同一の要件。欠けた層を下の層の値で補って受理すると、
    # 同じ入力でも読み手によって有効値が変わりうるため、§8 の一致が崩れる）。
    if 'profile.robot' not in flat:
        raise ProfileError('profile 節がありません')
    if 'profile.unit' not in flat:
        raise ProfileError('profile.unit がありません')
    if 'profile.schema_version' not in flat:
        raise ProfileError('profile.schema_version がありません')
    for key, value in flat.items():
        if key not in DEFAULTS:
            warnings.append(f'未知のキー {key} は無視します')
            continue
        if key in _STR_KEYS:
            if not isinstance(value, str):
                raise ProfileError(f'{key} が文字列ではありません: {value!r}')
            resolved[key] = value
        elif key in _INT_KEYS:
            resolved[key] = _as_int(key, value)
        else:
            resolved[key] = _as_float(key, value)
    check_identity(resolved)


def check_identity(resolved):
    """profile 節の同一性（robot / unit / schema_version）の確認。
    ファイル経由の解決と、ROS パラメータ経由の解決で共用する。"""
    if resolved['profile.robot'] != ROBOT_NAME:
        raise ProfileError(f"profile.robot が {ROBOT_NAME} ではありません: {resolved['profile.robot']}")
    if not resolved['profile.unit']:
        raise ProfileError('profile.unit がありません')
    if resolved['profile.schema_version'] != SCHEMA_VERSION:
        raise ProfileError(f"未対応の schema_version です: {resolved['profile.schema_version']}"
                           f'（対応は {SCHEMA_VERSION}）')


def validate_resolved(resolved):
    """解決済み有効値の範囲検証（既存機種のローダの検証と同種の物理的な健全性確認）。"""
    def num(key):
        return float(resolved[key])

    def fail(key, what):
        raise ProfileError(f'{key} が {what} ではありません: {resolved[key]!r}')

    for key in DEFAULTS:
        if key not in _STR_KEYS and not math.isfinite(num(key)):
            fail(key, '有限な数値')
    # 質量はすべて正（質量配分は URDF の inertial を正とする写し）。
    for key in _MASS_KEYS:
        if num(key) <= 0:
            fail(key, '正の有限値')
    # 幾何の長さはすべて正。肩の y 配置だけは側で符号が決まる。
    for key in _GEOMETRY_KEYS:
        if key.endswith('shoulder_y_m'):
            continue
        if num(key) <= 0:
            fail(key, '正の有限値')
    if num('upper_body.arms.left.geometry.shoulder_y_m') <= 0:
        fail('upper_body.arms.left.geometry.shoulder_y_m', '正の有限値')
    if num('upper_body.arms.right.geometry.shoulder_y_m') >= 0:
        fail('upper_body.arms.right.geometry.shoulder_y_m', '負の有限値')
    # 股配置は基準フレームの規約（y 左）に対する符号の確認。
    if num('body.hip_positions.left_y_m') <= 0:
        fail('body.hip_positions.left_y_m', '正の有限値')
    if num('body.hip_positions.right_y_m') >= 0:
        fail('body.hip_positions.right_y_m', '負の有限値')
    for prefix, joints in _DRIVE_SECTIONS:
        for joint in joints:
            drive = f'{prefix}.{joint}'
            # stiffness / damping / force_limit は SO-101 側と同じく 0 以上。
            # 摩擦・減衰も物理量として 0 以上。
            for leaf in ('stiffness', 'damping', 'force_limit_nm',
                         'joint_friction', 'angular_damping'):
                if num(f'{drive}.{leaf}') < 0:
                    fail(f'{drive}.{leaf}', '0 以上の有限値')
            if int(resolved[f'{drive}.sign']) not in (1, -1):
                fail(f'{drive}.sign', '+1 または -1')
    for prefix in _SERVO_PREFIXES:
        if num(f'{prefix}.goal_speed') <= 0:
            fail(f'{prefix}.goal_speed', '正の有限値')
        if num(f'{prefix}.goal_acc') < 0:
            fail(f'{prefix}.goal_acc', '0 以上の有限値')
    # imu.mount の各量は冒頭の有限性チェックのみ（DiffDrive の sonar.mount と同じ）。


def resolve(type_root=None, unit_root=None):
    """型式既定と個体プロファイル（どちらも None 可 = その層なし）を
    コード既定値の上に重ねて有効値を確定する。(有効値, 警告) を返す。"""
    resolved = dict(DEFAULTS)
    warnings = []
    for root in (type_root, unit_root):
        if root is not None:
            _apply_layer(resolved, root, warnings)
    validate_resolved(resolved)
    return resolved, warnings


def _format(value):
    """正規化ダンプの数値表記。Unity 側（float の "R" 表記）と揃える:
    整数値は小数点なし、それ以外は最短の往復可能な 10 進表記。"""
    if isinstance(value, str):
        return value
    if isinstance(value, int):
        return str(value)
    value = float(value)
    if value == int(value) and abs(value) < 1e15:
        return str(int(value))
    return repr(value)


def canonical_dump(resolved):
    """解決済み有効値の正規化ダンプ（key=value の行のリスト、schema の並び順）。"""
    return [f'{key}={_format(resolved[key])}' for key in DEFAULTS]


def profile_hash(resolved):
    """解決済みプロファイルの同一性確認用ハッシュ（正規化ダンプの SHA-256 先頭 12 桁）。
    既存機種のローダの ComputeHash / profile_hash と同じ計算。"""
    dump = '\n'.join(canonical_dump(resolved))
    return hashlib.sha256(dump.encode('utf-8')).hexdigest()[:12]
