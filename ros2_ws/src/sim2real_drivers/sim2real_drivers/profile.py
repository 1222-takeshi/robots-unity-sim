"""個体プロファイル（docs/sim2real/parameter_profiles.md）の解決（ROS 非依存）。

プロファイルは ROS 2 パラメータ YAML の形で、層は
コード既定値 < 型式既定ファイル < 個体プロファイル の順で重ねる（後が勝つ）。
DiffDriveNode は同じ schema をドット名の ROS パラメータとして宣言して読み、
本モジュールはファイルからの解決・検証と、解決済み有効値の正規化ダンプ／
ハッシュ（Unity 側ローダと一致させる）を担当する。検証の流儀は Unity 側
（DiffDriveProfileResolver）と揃え、新しい基準は作らない。
"""
import hashlib
import math

import yaml

ROBOT_NAME = 'diffdrive'
SCHEMA_VERSION = 1

# schema の葉キーとコード既定値（正規化ダンプの並び順を兼ねる）。
# 幾何の既定は型式既定プロファイル（profiles/diffdrive/default.yaml）と同値で、
# 2026-11-29 実測（車輪径 0.067183 m、トレッド 0.12873 m）。
DEFAULTS = {
    'profile.robot': 'diffdrive',
    'profile.unit': 'default',
    'profile.schema_version': 1,
    'vehicle.wheel_diameter_m': 0.067183,
    'vehicle.wheel_separation_m': 0.12873,
    'wheels.left.motor.gain': 1.0,
    'wheels.left.motor.deadband_rad_per_s': 0.0,
    'wheels.left.motor.time_constant_s': 0.0,
    'wheels.right.motor.gain': 1.0,
    'wheels.right.motor.deadband_rad_per_s': 0.0,
    'wheels.right.motor.time_constant_s': 0.0,
    'firmware.target_rpm_max': 50.0,
    'firmware.ramp_rpm_per_step': 5.0,
    'firmware.control_period_s': 0.1,
    'firmware.watchdog_s': 0.3,
    'firmware.encoder.firmware_slits': 24.0,
    'firmware.encoder.true_slits': 20.0,
    'firmware.encoder.gear_ratio': 1.0,
    'firmware.encoder.edges_per_slit': 1.0,
    'lidar.beam_count': 360,
    'lidar.range_min_m': 0.12,
    'lidar.range_max_m': 8.0,
    'lidar.publish_rate_hz': 5.0,
    'camera.image_width_px': 640,
    'camera.image_height_px': 480,
    'camera.horizontal_fov_deg': 62.2,
    'camera.publish_rate_hz': 10.0,
    'sonar.range_min_m': 0.02,
    'sonar.range_max_m': 4.0,
    'sonar.field_of_view_rad': 0.261799,
    'sonar.range_variance_m2': 0.0001,
    'sonar.publish_rate_hz': 10.0,
    'sonar.mount.forward_m': 0.10,
    'sonar.mount.side_m': 0.05,
    'sonar.mount.up_m': 0.10,
    'sonar.mount.yaw_deg': 45.0,
    'sonar.mount.tilt_deg': 7.0,
}

_INT_KEYS = ('profile.schema_version', 'lidar.beam_count',
             'camera.image_width_px', 'camera.image_height_px')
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
    ファイル経由の解決と、ROS パラメータ経由の解決（DiffDriveNode）で共用する。"""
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
    for key in ('vehicle.wheel_diameter_m', 'vehicle.wheel_separation_m'):
        if num(key) <= 0:
            fail(key, '正の有限値')
    for side in ('left', 'right'):
        prefix = f'wheels.{side}.motor'
        if num(prefix + '.gain') <= 0:
            fail(prefix + '.gain', '正の有限値')
        for leaf in ('deadband_rad_per_s', 'time_constant_s'):
            if num(f'{prefix}.{leaf}') < 0:
                fail(f'{prefix}.{leaf}', '0 以上の有限値')
    if num('firmware.target_rpm_max') <= 0:
        fail('firmware.target_rpm_max', '正の有限値')
    if num('firmware.ramp_rpm_per_step') < 0:
        fail('firmware.ramp_rpm_per_step', '0 以上の有限値')
    if num('firmware.control_period_s') <= 0:
        fail('firmware.control_period_s', '正の有限値')
    if num('firmware.watchdog_s') < 0:
        fail('firmware.watchdog_s', '0 以上の有限値')
    for leaf in ('firmware_slits', 'true_slits', 'gear_ratio', 'edges_per_slit'):
        if num('firmware.encoder.' + leaf) <= 0:
            fail('firmware.encoder.' + leaf, '正の有限値')
    # LiDAR は Unity 側 DiffDriveLidarMath.IsValidConfiguration と同じ条件。
    if int(resolved['lidar.beam_count']) < 3:
        fail('lidar.beam_count', '3 以上')
    if num('lidar.range_min_m') < 0:
        fail('lidar.range_min_m', '0 以上の有限値')
    if num('lidar.range_max_m') <= num('lidar.range_min_m'):
        fail('lidar.range_max_m', 'range_min_m より大きい有限値')
    if num('lidar.publish_rate_hz') <= 0:
        fail('lidar.publish_rate_hz', '正の有限値')
    # camera は Unity 側 DiffDriveCameraMath.IsValidConfiguration のうち schema にある量の条件。
    for key in ('camera.image_width_px', 'camera.image_height_px'):
        if int(resolved[key]) <= 0:
            fail(key, '正の整数')
    if not 0 < num('camera.horizontal_fov_deg') < 180:
        fail('camera.horizontal_fov_deg', '0 より大きく 180 未満の有限値')
    if num('camera.publish_rate_hz') <= 0:
        fail('camera.publish_rate_hz', '正の有限値')
    # sonar は Unity 側 DiffDriveSonarMath.IsValidConfiguration のうち schema にある量の条件。
    # mount の各量は冒頭の有限性チェックのみ。
    if num('sonar.range_min_m') < 0:
        fail('sonar.range_min_m', '0 以上の有限値')
    if num('sonar.range_max_m') <= num('sonar.range_min_m'):
        fail('sonar.range_max_m', 'range_min_m より大きい有限値')
    if not 0 < num('sonar.field_of_view_rad') < math.pi:
        fail('sonar.field_of_view_rad', '0 より大きく π 未満の有限値')
    if num('sonar.range_variance_m2') < 0:
        fail('sonar.range_variance_m2', '0 以上の有限値')
    if num('sonar.publish_rate_hz') <= 0:
        fail('sonar.publish_rate_hz', '正の有限値')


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


def geometry_of(resolved):
    """ノードが使う幾何への読み替え（直径→半径の変換はここ 1 か所、設計 §5）。"""
    return resolved['vehicle.wheel_diameter_m'] / 2.0, resolved['vehicle.wheel_separation_m']
