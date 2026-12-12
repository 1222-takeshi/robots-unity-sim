"""個体プロファイルの解決（設計書 parameter_profiles.md §7.1・§8）。

Unity 側ローダ（DiffDriveProfileResolver）と同じ入力からは同じ有効値・同じ
正規化ダンプ・同じハッシュが得られることを、両側で共有するゴールデン値で固定する。
ゴールデン値は unity/Assets/Robots/DiffDrive/Tests/Editor/DiffDriveProfileTests.cs
の Reconcile_* テストと同じものを使う（どちらかを変えたら両方を直す）。
"""
from pathlib import Path

import pytest

from sim2real_drivers import profile
from sim2real_drivers.profile import ProfileError

# Unity 側テストと共有する個体プロファイルのフィクスチャ（文面まで同一に保つ）。
UNIT_YAML = """\
/**:
  ros__parameters:
    profile:
      robot: diffdrive
      unit: unit-reconcile
      schema_version: 1
    vehicle:
      wheel_diameter_m: 0.08
    wheels:
      left:
        motor:
          gain: 0.9
          deadband_rad_per_s: 0.5
          time_constant_s: 0.2
    firmware:
      watchdog_s: 0.45
      encoder:
        true_slits: 18.0
    lidar:
      range_max_m: 6.5
    camera:
      image_width_px: 320
      image_height_px: 240
    sonar:
      range_max_m: 3.5
      mount:
        yaw_deg: 40.0
"""

EXPECTED_DEFAULT_DUMP = [
    'profile.robot=diffdrive',
    'profile.unit=default',
    'profile.schema_version=1',
    'vehicle.wheel_diameter_m=0.067183',
    'vehicle.wheel_separation_m=0.12873',
    'wheels.left.motor.gain=1',
    'wheels.left.motor.deadband_rad_per_s=0',
    'wheels.left.motor.time_constant_s=0',
    'wheels.right.motor.gain=1',
    'wheels.right.motor.deadband_rad_per_s=0',
    'wheels.right.motor.time_constant_s=0',
    'firmware.target_rpm_max=50',
    'firmware.ramp_rpm_per_step=5',
    'firmware.control_period_s=0.1',
    'firmware.watchdog_s=0.3',
    'firmware.encoder.firmware_slits=24',
    'firmware.encoder.true_slits=20',
    'firmware.encoder.gear_ratio=1',
    'firmware.encoder.edges_per_slit=1',
    'lidar.beam_count=360',
    'lidar.range_min_m=0.12',
    'lidar.range_max_m=8',
    'lidar.publish_rate_hz=5',
    'camera.image_width_px=640',
    'camera.image_height_px=480',
    'camera.horizontal_fov_deg=62.2',
    'camera.publish_rate_hz=10',
    'sonar.range_min_m=0.02',
    'sonar.range_max_m=4',
    'sonar.field_of_view_rad=0.261799',
    'sonar.range_variance_m2=0.0001',
    'sonar.publish_rate_hz=10',
    'sonar.mount.forward_m=0.1',
    'sonar.mount.side_m=0.05',
    'sonar.mount.up_m=0.1',
    'sonar.mount.yaw_deg=45',
    'sonar.mount.tilt_deg=7',
]
EXPECTED_DEFAULT_HASH = '675aeae4b209'

EXPECTED_UNIT_DUMP = [
    'profile.robot=diffdrive',
    'profile.unit=unit-reconcile',
    'profile.schema_version=1',
    'vehicle.wheel_diameter_m=0.08',
    'vehicle.wheel_separation_m=0.12873',
    'wheels.left.motor.gain=0.9',
    'wheels.left.motor.deadband_rad_per_s=0.5',
    'wheels.left.motor.time_constant_s=0.2',
    'wheels.right.motor.gain=1',
    'wheels.right.motor.deadband_rad_per_s=0',
    'wheels.right.motor.time_constant_s=0',
    'firmware.target_rpm_max=50',
    'firmware.ramp_rpm_per_step=5',
    'firmware.control_period_s=0.1',
    'firmware.watchdog_s=0.45',
    'firmware.encoder.firmware_slits=24',
    'firmware.encoder.true_slits=18',
    'firmware.encoder.gear_ratio=1',
    'firmware.encoder.edges_per_slit=1',
    'lidar.beam_count=360',
    'lidar.range_min_m=0.12',
    'lidar.range_max_m=6.5',
    'lidar.publish_rate_hz=5',
    'camera.image_width_px=320',
    'camera.image_height_px=240',
    'camera.horizontal_fov_deg=62.2',
    'camera.publish_rate_hz=10',
    'sonar.range_min_m=0.02',
    'sonar.range_max_m=3.5',
    'sonar.field_of_view_rad=0.261799',
    'sonar.range_variance_m2=0.0001',
    'sonar.publish_rate_hz=10',
    'sonar.mount.forward_m=0.1',
    'sonar.mount.side_m=0.05',
    'sonar.mount.up_m=0.1',
    'sonar.mount.yaw_deg=40',
    'sonar.mount.tilt_deg=7',
]
EXPECTED_UNIT_HASH = '26ccc649abae'


def _type_default_path():
    for parent in Path(__file__).resolve().parents:
        cand = parent / 'profiles' / 'diffdrive' / 'default.yaml'
        if cand.is_file():
            return cand
    raise AssertionError('profiles/diffdrive/default.yaml が見つかりません')


def _unit_root(tmp_path):
    path = tmp_path / 'unit.yaml'
    path.write_text(UNIT_YAML, encoding='utf-8')
    return profile.load_file(path)


def test_no_files_resolves_to_code_defaults():
    resolved, warnings = profile.resolve()
    assert warnings == []
    assert resolved['profile.unit'] == 'default'
    # 幾何のコード既定は実測値（旧仮値 0.033 / 0.16 ではない）
    radius, track = profile.geometry_of(resolved)
    assert radius == pytest.approx(0.0335915)
    assert track == pytest.approx(0.12873)
    assert profile.canonical_dump(resolved) == EXPECTED_DEFAULT_DUMP
    assert profile.profile_hash(resolved) == EXPECTED_DEFAULT_HASH


def test_type_default_file_matches_code_defaults():
    resolved, warnings = profile.resolve(profile.load_file(_type_default_path()))
    assert warnings == []
    assert resolved == profile.DEFAULTS
    assert profile.canonical_dump(resolved) == EXPECTED_DEFAULT_DUMP
    assert profile.profile_hash(resolved) == EXPECTED_DEFAULT_HASH


def test_unit_profile_overrides_only_specified_keys(tmp_path):
    resolved, warnings = profile.resolve(profile.load_file(_type_default_path()),
                                         _unit_root(tmp_path))
    assert warnings == []
    assert resolved['profile.unit'] == 'unit-reconcile'
    assert resolved['vehicle.wheel_diameter_m'] == pytest.approx(0.08)
    # 書いていない量は下の層（型式既定＝コード既定）のまま
    assert resolved['vehicle.wheel_separation_m'] == pytest.approx(0.12873)
    assert resolved['wheels.right.motor.gain'] == pytest.approx(1.0)
    assert resolved['firmware.watchdog_s'] == pytest.approx(0.45)
    assert resolved['firmware.encoder.true_slits'] == pytest.approx(18.0)
    assert resolved['lidar.range_max_m'] == pytest.approx(6.5)
    assert resolved['camera.image_width_px'] == 320
    assert resolved['sonar.mount.yaw_deg'] == pytest.approx(40.0)
    # Unity 側と共有するゴールデン（§8 の解決の一致）
    assert profile.canonical_dump(resolved) == EXPECTED_UNIT_DUMP
    assert profile.profile_hash(resolved) == EXPECTED_UNIT_HASH


def _root_from_text(tmp_path, text):
    path = tmp_path / 'p.yaml'
    path.write_text(text, encoding='utf-8')
    return profile.load_file(path)


def test_rejects_robot_mismatch(tmp_path):
    root = _root_from_text(tmp_path, UNIT_YAML.replace('robot: diffdrive', 'robot: so101'))
    with pytest.raises(ProfileError, match='profile.robot'):
        profile.resolve(None, root)


def test_rejects_unsupported_schema_version(tmp_path):
    root = _root_from_text(tmp_path, UNIT_YAML.replace('schema_version: 1', 'schema_version: 2'))
    with pytest.raises(ProfileError, match='schema_version'):
        profile.resolve(None, root)


def test_rejects_missing_profile_section(tmp_path):
    root = _root_from_text(tmp_path, '/**:\n  ros__parameters:\n    vehicle:\n'
                                     '      wheel_diameter_m: 0.08\n')
    with pytest.raises(ProfileError, match='profile'):
        profile.resolve(None, root)


def test_rejects_layer_missing_unit(tmp_path):
    # profile 節は層ごとに robot / unit / schema_version の3つが必須（Unity 側と同一）。
    root = _root_from_text(tmp_path, UNIT_YAML.replace('      unit: unit-reconcile\n', ''))
    with pytest.raises(ProfileError, match='profile.unit'):
        profile.resolve(None, root)


def test_rejects_layer_missing_schema_version(tmp_path):
    root = _root_from_text(tmp_path, UNIT_YAML.replace('      schema_version: 1\n', ''))
    with pytest.raises(ProfileError, match='profile.schema_version'):
        profile.resolve(None, root)


def test_rejects_negative_deadband(tmp_path):
    root = _root_from_text(tmp_path, UNIT_YAML.replace('deadband_rad_per_s: 0.5',
                                                       'deadband_rad_per_s: -0.5'))
    with pytest.raises(ProfileError, match='deadband_rad_per_s'):
        profile.resolve(None, root)


def test_rejects_invalid_lidar_beam_count(tmp_path):
    root = _root_from_text(tmp_path, UNIT_YAML.replace('range_max_m: 6.5', 'beam_count: 2'))
    with pytest.raises(ProfileError, match='beam_count'):
        profile.resolve(None, root)


def test_unit_overrides_camera_and_sonar(tmp_path):
    resolved, warnings = profile.resolve(None, _unit_root(tmp_path))
    assert warnings == []
    assert resolved['camera.image_width_px'] == 320
    assert resolved['camera.image_height_px'] == 240
    assert resolved['sonar.range_max_m'] == pytest.approx(3.5)
    assert resolved['sonar.mount.yaw_deg'] == pytest.approx(40.0)
    # 書いていない量は下の層のまま
    assert resolved['camera.horizontal_fov_deg'] == pytest.approx(62.2)
    assert resolved['sonar.range_min_m'] == pytest.approx(0.02)
    assert resolved['sonar.mount.tilt_deg'] == pytest.approx(7.0)
    dump = profile.canonical_dump(resolved)
    for line in ('camera.image_width_px=320', 'camera.image_height_px=240',
                 'sonar.range_max_m=3.5', 'sonar.mount.yaw_deg=40'):
        assert line in dump


def test_rejects_camera_fov_of_180_deg(tmp_path):
    root = _root_from_text(tmp_path, UNIT_YAML.replace('image_width_px: 320',
                                                       'horizontal_fov_deg: 180'))
    with pytest.raises(ProfileError, match='camera.horizontal_fov_deg'):
        profile.resolve(None, root)


@pytest.mark.parametrize('range_max', ['0.02', '0.01'])
def test_rejects_sonar_range_max_not_above_min(tmp_path, range_max):
    root = _root_from_text(tmp_path, UNIT_YAML.replace('range_max_m: 3.5',
                                                       f'range_max_m: {range_max}'))
    with pytest.raises(ProfileError, match='sonar.range_max_m'):
        profile.resolve(None, root)


def test_rejects_non_integral_camera_width(tmp_path):
    root = _root_from_text(tmp_path, UNIT_YAML.replace('image_width_px: 320',
                                                       'image_width_px: 640.5'))
    with pytest.raises(ProfileError, match='camera.image_width_px'):
        profile.resolve(None, root)


def test_unknown_key_warns_but_resolves(tmp_path):
    root = _root_from_text(tmp_path, UNIT_YAML.replace('      wheel_diameter_m: 0.08\n',
                                                       '      wheel_diameter_m: 0.08\n'
                                                       '      unknown_thing_m: 3\n'))
    resolved, warnings = profile.resolve(None, root)
    assert resolved['vehicle.wheel_diameter_m'] == pytest.approx(0.08)
    assert len(warnings) == 1 and 'unknown_thing_m' in warnings[0]
