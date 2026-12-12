"""個体プロファイル（docs/sim2real/parameter_profiles.md §6）の解決（ROS 非依存）。

プロファイルは ROS 2 パラメータ YAML の形で、層は
コード既定値 < 型式既定ファイル < 個体プロファイル の順で重ねる（後が勝つ）。
DriverNode は同じ schema をドット名の ROS パラメータとして宣言して読み、
本モジュールはファイルからの解決・検証と、解決済み有効値の正規化ダンプ／
ハッシュ（Unity 側ローダと一致させる）を担当する。検証の流儀は Unity 側
（SO101ProfileResolver）および DiffDrive 側（sim2real_drivers/profile.py）と
揃え、新しい基準は作らない。

SO-101 のプロファイルが持つのは rad / SI の世界の量（関節ごとの drive 特性と
サーボ指令特性）だけ。ticks 換算に属する量（offset_ticks / direction /
min・max [rad]）は較正 YAML 側の正で、ここには複製しない（設計 §6.3）。
"""
import hashlib
import math

import yaml

from so101_hardware.protocol import GOAL_ACC_MAX, GOAL_SPEED_MAX

ROBOT_NAME = 'so101'
SCHEMA_VERSION = 1

# 関節の並びは較正 YAML・URDF・Unity 側 SO101JointMath と同じものを使う（設計 §4）。
JOINTS = ('shoulder_pan', 'shoulder_lift', 'elbow_flex',
          'wrist_flex', 'wrist_roll', 'gripper')

# drive のコード既定値。Unity の SO101DriveConfig.asset（現在の正）と同値。
# damping は shoulder_pan / shoulder_lift だけ 400（ステップ応答の調整で
# 100 から上げた値。他関節は 100）。
_DRIVE_DEFAULTS = {
    'shoulder_pan': {'stiffness': 10000.0, 'damping': 400.0},
    'shoulder_lift': {'stiffness': 40000.0, 'damping': 400.0},
    'elbow_flex': {'stiffness': 10000.0, 'damping': 100.0},
    'wrist_flex': {'stiffness': 10000.0, 'damping': 100.0},
    'wrist_roll': {'stiffness': 10000.0, 'damping': 100.0},
    'gripper': {'stiffness': 10000.0, 'damping': 100.0},
}
_DRIVE_COMMON = {'force_limit_nm': 10.0, 'joint_friction': 0.05,
                 'angular_damping': 0.05, 'sign': 1}
_DRIVE_KEYS = ('stiffness', 'damping', 'force_limit_nm',
               'joint_friction', 'angular_damping', 'sign')

# schema の葉キーとコード既定値（正規化ダンプの並び順を兼ねる）。
DEFAULTS = {
    'profile.robot': 'so101',
    'profile.unit': 'default',
    'profile.schema_version': 1,
}
for _joint in JOINTS:
    _drive = {**_DRIVE_COMMON, **_DRIVE_DEFAULTS[_joint]}
    for _key in _DRIVE_KEYS:
        DEFAULTS[f'joints.{_joint}.drive.{_key}'] = _drive[_key]
# サーボ指令特性。sts3215.py のコンストラクタ既定（1000 / 50）と同値。
DEFAULTS['servo.goal_speed'] = 1000
DEFAULTS['servo.goal_acc'] = 50

_INT_KEYS = tuple(
    ['profile.schema_version', 'servo.goal_speed', 'servo.goal_acc']
    + [f'joints.{j}.drive.sign' for j in JOINTS])
_STR_KEYS = ('profile.robot', 'profile.unit')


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
    # （Unity 側ローダと同一の要件。欠けた層を下の層の値で補って受理すると、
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
    ファイル経由の解決と、ROS パラメータ経由の解決（DriverNode）で共用する。"""
    if resolved['profile.robot'] != ROBOT_NAME:
        raise ProfileError(f"profile.robot が {ROBOT_NAME} ではありません: {resolved['profile.robot']}")
    if not resolved['profile.unit']:
        raise ProfileError('profile.unit がありません')
    if resolved['profile.schema_version'] != SCHEMA_VERSION:
        raise ProfileError(f"未対応の schema_version です: {resolved['profile.schema_version']}"
                           f'（対応は {SCHEMA_VERSION}）')


def validate_resolved(resolved):
    """解決済み有効値の範囲検証（Unity 側ローダの検証と対）。"""
    def num(key):
        return float(resolved[key])

    def fail(key, what):
        raise ProfileError(f'{key} が {what} ではありません: {resolved[key]!r}')

    for key in DEFAULTS:
        if key not in _STR_KEYS and not math.isfinite(num(key)):
            fail(key, '有限な数値')
    for joint in JOINTS:
        prefix = f'joints.{joint}.drive'
        # stiffness / damping / force_limit は Unity 側 SO101DriveConfig の
        # OnValidate と同じく 0 以上。摩擦・減衰も物理量として 0 以上。
        for leaf in ('stiffness', 'damping', 'force_limit_nm',
                     'joint_friction', 'angular_damping'):
            if num(f'{prefix}.{leaf}') < 0:
                fail(f'{prefix}.{leaf}', '0 以上の有限値')
        # sign は Unity 側と同じく +1 / -1 のみ。
        if int(resolved[f'{prefix}.sign']) not in (1, -1):
            fail(f'{prefix}.sign', '+1 または -1')
    # サーボ指令特性の範囲はレジスタの上限そのもの（protocol の定数。
    # sts3215.py のコンストラクタ検証と同じ条件）。
    if not 0 <= int(resolved['servo.goal_speed']) <= GOAL_SPEED_MAX:
        fail('servo.goal_speed', f'0 以上 {GOAL_SPEED_MAX} 以下の整数')
    if not 0 <= int(resolved['servo.goal_acc']) <= GOAL_ACC_MAX:
        fail('servo.goal_acc', f'0 以上 {GOAL_ACC_MAX} 以下の整数')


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
    Unity 側ローダの ComputeHash と同じ計算。"""
    dump = '\n'.join(canonical_dump(resolved))
    return hashlib.sha256(dump.encode('utf-8')).hexdigest()[:12]


def servo_of(resolved):
    """ノードがバスへ渡すサーボ指令特性（goal_speed [steps/s], goal_acc）。"""
    return int(resolved['servo.goal_speed']), int(resolved['servo.goal_acc'])
