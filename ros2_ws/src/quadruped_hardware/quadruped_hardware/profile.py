"""個体プロファイル（docs/sim2real/parameter_profiles.md）の解決（ROS 非依存）。

プロファイルは ROS 2 パラメータ YAML の形で、層は
コード既定値 < 型式既定ファイル < 個体プロファイル の順で重ねる（後が勝つ）。
本モジュールはファイルからの解決・検証と、解決済み有効値の正規化ダンプ／
ハッシュを担当する。検証の流儀は DiffDrive 側（sim2real_drivers/profile.py）
および SO-101 側（so101_hardware/profile.py）と揃え、新しい基準は作らない。

quadruped のプロファイルが持つのは rad / SI の世界の量（胴体・脚の幾何、
関節ごとの drive 特性、サーボ指令特性、IMU 取り付け位置）だけ。
較正に属する量（脚ごとの direction / offset、knee_offset、min・max と
角度→パルス変換）は較正ファイル側の正で、ここには複製しない
（設計メモ「4脚用・ヒューマノイド用シミュレーション土台の設計」§4.3、
SO-101 の §6.3 の原則どおり）。歩容パラメータ（stride 等）は個体差では
ないため持たない（parameter_profiles.md §3.3）。

幾何のコード既定値は型式既定プロファイル（profiles/quadruped/default.yaml）
と同値で、出典は mini-quadruped リポジトリの一次情報（脚長は
software/leg_ik.hpp、股配置は docs/FRAME_DESIGN.md、中立股高は
software/gait.hpp）。質量・drive・サーボ特性は未実測の仮値で、
型式既定ファイル側に仮値であることと出典を明記している。
"""
import hashlib
import math

import yaml

ROBOT_NAME = 'quadruped'
SCHEMA_VERSION = 1

# 脚と関節の並びは URDF（quadruped_description）・mini-quadruped 側の
# 脚順（FL / FR / RL / RR）と同一のものを使う（設計 §4）。
LEGS = ('fl', 'fr', 'rl', 'rr')
JOINTS = ('hip_pitch', 'knee')

# drive のコード既定値（全関節共通）。quadruped の Unity 資産はまだないため、
# stiffness / damping / joint_friction / angular_damping は SO-101 型式既定の
# 名目値を出発点の仮値として流用する。force_limit_nm は MG90S のストール
# トルク 1.8 kg·cm（4.8 V、FRAME_DESIGN、ASSUMED）の換算で、URDF の
# limit effort と同値。
_DRIVE_DEFAULTS = {'stiffness': 10000.0, 'damping': 100.0,
                   'force_limit_nm': 0.18, 'joint_friction': 0.05,
                   'angular_damping': 0.05, 'sign': 1}
_DRIVE_KEYS = ('stiffness', 'damping', 'force_limit_nm',
               'joint_friction', 'angular_damping', 'sign')

# サーボ指令特性（rad の世界）のコード既定値。goal_speed は MG90S 級の
# 公称速度（URDF の velocity limit と同値、ASSUMED）。goal_acc は
# goal_speed へ 0.1 s で到達する応答を仮定した仮値。
_SERVO_DEFAULTS = {'goal_speed': 8.7, 'goal_acc': 87.0}

# schema の葉キーとコード既定値（正規化ダンプの並び順を兼ねる）。
DEFAULTS = {
    'profile.robot': 'quadruped',
    'profile.unit': 'default',
    'profile.schema_version': 1,
    'body.mass_kg': 0.200,
    'body.hip_positions.front_x_m': 0.045,
    'body.hip_positions.rear_x_m': -0.045,
    'body.hip_positions.left_y_m': 0.036,
    'body.hip_positions.right_y_m': -0.036,
    'body.neutral_hip_height_m': 0.095,
}
for _leg in LEGS:
    DEFAULTS[f'legs.{_leg}.geometry.l1_m'] = 0.050
    DEFAULTS[f'legs.{_leg}.geometry.l2_m'] = 0.060
    DEFAULTS[f'legs.{_leg}.geometry.elbow_sign'] = 1
    for _joint in JOINTS:
        for _key in _DRIVE_KEYS:
            DEFAULTS[f'legs.{_leg}.drive.{_joint}.{_key}'] = _DRIVE_DEFAULTS[_key]
    DEFAULTS[f'legs.{_leg}.servo.goal_speed'] = _SERVO_DEFAULTS['goal_speed']
    DEFAULTS[f'legs.{_leg}.servo.goal_acc'] = _SERVO_DEFAULTS['goal_acc']
DEFAULTS['imu.mount.forward_m'] = 0.0
DEFAULTS['imu.mount.side_m'] = 0.0
DEFAULTS['imu.mount.up_m'] = 0.0

_INT_KEYS = tuple(
    ['profile.schema_version']
    + [f'legs.{leg}.geometry.elbow_sign' for leg in LEGS]
    + [f'legs.{leg}.drive.{joint}.sign' for leg in LEGS for joint in JOINTS])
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
    # （既存2機種のローダと同一の要件。欠けた層を下の層の値で補って受理すると、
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
    """解決済み有効値の範囲検証（既存2機種のローダの検証と同種の物理的な健全性確認）。"""
    def num(key):
        return float(resolved[key])

    def fail(key, what):
        raise ProfileError(f'{key} が {what} ではありません: {resolved[key]!r}')

    for key in DEFAULTS:
        if key not in _STR_KEYS and not math.isfinite(num(key)):
            fail(key, '有限な数値')
    if num('body.mass_kg') <= 0:
        fail('body.mass_kg', '正の有限値')
    # 股配置は基準フレームの規約（x 前方・y 左）に対する符号の確認。
    if num('body.hip_positions.front_x_m') <= 0:
        fail('body.hip_positions.front_x_m', '正の有限値')
    if num('body.hip_positions.rear_x_m') >= 0:
        fail('body.hip_positions.rear_x_m', '負の有限値')
    if num('body.hip_positions.left_y_m') <= 0:
        fail('body.hip_positions.left_y_m', '正の有限値')
    if num('body.hip_positions.right_y_m') >= 0:
        fail('body.hip_positions.right_y_m', '負の有限値')
    if num('body.neutral_hip_height_m') <= 0:
        fail('body.neutral_hip_height_m', '正の有限値')
    for leg in LEGS:
        prefix = f'legs.{leg}'
        for leaf in ('l1_m', 'l2_m'):
            if num(f'{prefix}.geometry.{leaf}') <= 0:
                fail(f'{prefix}.geometry.{leaf}', '正の有限値')
        # elbow_sign は SO-101 側の drive sign と同じく +1 / -1 のみ。
        if int(resolved[f'{prefix}.geometry.elbow_sign']) not in (1, -1):
            fail(f'{prefix}.geometry.elbow_sign', '+1 または -1')
        for joint in JOINTS:
            drive = f'{prefix}.drive.{joint}'
            # stiffness / damping / force_limit は SO-101 側と同じく 0 以上。
            # 摩擦・減衰も物理量として 0 以上。
            for leaf in ('stiffness', 'damping', 'force_limit_nm',
                         'joint_friction', 'angular_damping'):
                if num(f'{drive}.{leaf}') < 0:
                    fail(f'{drive}.{leaf}', '0 以上の有限値')
            if int(resolved[f'{drive}.sign']) not in (1, -1):
                fail(f'{drive}.sign', '+1 または -1')
        if num(f'{prefix}.servo.goal_speed') <= 0:
            fail(f'{prefix}.servo.goal_speed', '正の有限値')
        if num(f'{prefix}.servo.goal_acc') < 0:
            fail(f'{prefix}.servo.goal_acc', '0 以上の有限値')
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
    既存2機種のローダの ComputeHash / profile_hash と同じ計算。"""
    dump = '\n'.join(canonical_dump(resolved))
    return hashlib.sha256(dump.encode('utf-8')).hexdigest()[:12]
