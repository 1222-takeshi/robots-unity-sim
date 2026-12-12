"""個体プロファイルの解決（設計書 parameter_profiles.md §7.1・§8）。

既存2機種（DiffDrive / SO-101）と同じ方式で、同じ入力からは同じ有効値・
同じ正規化ダンプ・同じハッシュが得られることをゴールデン値で固定する。
quadruped の Unity 側ローダは未実装のため、ゴールデンは本テスト（ROS 側）
で先に固定し、Unity 側は実装時に本テストと同じ値に合わせる。
"""
from pathlib import Path

import pytest

from quadruped_hardware import profile
from quadruped_hardware.profile import ProfileError

# 個体プロファイルのフィクスチャ（Unity 側ができた時点で文面まで同一に保つ）。
UNIT_YAML = """\
/**:
  ros__parameters:
    profile:
      robot: quadruped
      unit: unit-reconcile
      schema_version: 1
    body:
      mass_kg: 0.24
    legs:
      fl:
        drive:
          hip_pitch:
            stiffness: 9000.0
        servo:
          goal_speed: 8.0
      rr:
        geometry:
          l2_m: 0.062
    imu:
      mount:
        forward_m: 0.01
"""

EXPECTED_DEFAULT_DUMP = [
    'profile.robot=quadruped',
    'profile.unit=default',
    'profile.schema_version=1',
    'body.mass_kg=0.2',
    'body.hip_positions.front_x_m=0.045',
    'body.hip_positions.rear_x_m=-0.045',
    'body.hip_positions.left_y_m=0.036',
    'body.hip_positions.right_y_m=-0.036',
    'body.neutral_hip_height_m=0.095',
    'legs.fl.geometry.l1_m=0.05',
    'legs.fl.geometry.l2_m=0.06',
    'legs.fl.geometry.elbow_sign=1',
    'legs.fl.drive.hip_pitch.stiffness=10000',
    'legs.fl.drive.hip_pitch.damping=100',
    'legs.fl.drive.hip_pitch.force_limit_nm=0.18',
    'legs.fl.drive.hip_pitch.joint_friction=0.05',
    'legs.fl.drive.hip_pitch.angular_damping=0.05',
    'legs.fl.drive.hip_pitch.sign=1',
    'legs.fl.drive.knee.stiffness=10000',
    'legs.fl.drive.knee.damping=100',
    'legs.fl.drive.knee.force_limit_nm=0.18',
    'legs.fl.drive.knee.joint_friction=0.05',
    'legs.fl.drive.knee.angular_damping=0.05',
    'legs.fl.drive.knee.sign=1',
    'legs.fl.servo.goal_speed=8.7',
    'legs.fl.servo.goal_acc=87',
    'legs.fr.geometry.l1_m=0.05',
    'legs.fr.geometry.l2_m=0.06',
    'legs.fr.geometry.elbow_sign=1',
    'legs.fr.drive.hip_pitch.stiffness=10000',
    'legs.fr.drive.hip_pitch.damping=100',
    'legs.fr.drive.hip_pitch.force_limit_nm=0.18',
    'legs.fr.drive.hip_pitch.joint_friction=0.05',
    'legs.fr.drive.hip_pitch.angular_damping=0.05',
    'legs.fr.drive.hip_pitch.sign=1',
    'legs.fr.drive.knee.stiffness=10000',
    'legs.fr.drive.knee.damping=100',
    'legs.fr.drive.knee.force_limit_nm=0.18',
    'legs.fr.drive.knee.joint_friction=0.05',
    'legs.fr.drive.knee.angular_damping=0.05',
    'legs.fr.drive.knee.sign=1',
    'legs.fr.servo.goal_speed=8.7',
    'legs.fr.servo.goal_acc=87',
    'legs.rl.geometry.l1_m=0.05',
    'legs.rl.geometry.l2_m=0.06',
    'legs.rl.geometry.elbow_sign=1',
    'legs.rl.drive.hip_pitch.stiffness=10000',
    'legs.rl.drive.hip_pitch.damping=100',
    'legs.rl.drive.hip_pitch.force_limit_nm=0.18',
    'legs.rl.drive.hip_pitch.joint_friction=0.05',
    'legs.rl.drive.hip_pitch.angular_damping=0.05',
    'legs.rl.drive.hip_pitch.sign=1',
    'legs.rl.drive.knee.stiffness=10000',
    'legs.rl.drive.knee.damping=100',
    'legs.rl.drive.knee.force_limit_nm=0.18',
    'legs.rl.drive.knee.joint_friction=0.05',
    'legs.rl.drive.knee.angular_damping=0.05',
    'legs.rl.drive.knee.sign=1',
    'legs.rl.servo.goal_speed=8.7',
    'legs.rl.servo.goal_acc=87',
    'legs.rr.geometry.l1_m=0.05',
    'legs.rr.geometry.l2_m=0.06',
    'legs.rr.geometry.elbow_sign=1',
    'legs.rr.drive.hip_pitch.stiffness=10000',
    'legs.rr.drive.hip_pitch.damping=100',
    'legs.rr.drive.hip_pitch.force_limit_nm=0.18',
    'legs.rr.drive.hip_pitch.joint_friction=0.05',
    'legs.rr.drive.hip_pitch.angular_damping=0.05',
    'legs.rr.drive.hip_pitch.sign=1',
    'legs.rr.drive.knee.stiffness=10000',
    'legs.rr.drive.knee.damping=100',
    'legs.rr.drive.knee.force_limit_nm=0.18',
    'legs.rr.drive.knee.joint_friction=0.05',
    'legs.rr.drive.knee.angular_damping=0.05',
    'legs.rr.drive.knee.sign=1',
    'legs.rr.servo.goal_speed=8.7',
    'legs.rr.servo.goal_acc=87',
    'imu.mount.forward_m=0',
    'imu.mount.side_m=0',
    'imu.mount.up_m=0',
]
EXPECTED_DEFAULT_HASH = '810806b20293'

EXPECTED_UNIT_DUMP = [
    'profile.robot=quadruped',
    'profile.unit=unit-reconcile',
    'profile.schema_version=1',
    'body.mass_kg=0.24',
    'body.hip_positions.front_x_m=0.045',
    'body.hip_positions.rear_x_m=-0.045',
    'body.hip_positions.left_y_m=0.036',
    'body.hip_positions.right_y_m=-0.036',
    'body.neutral_hip_height_m=0.095',
    'legs.fl.geometry.l1_m=0.05',
    'legs.fl.geometry.l2_m=0.06',
    'legs.fl.geometry.elbow_sign=1',
    'legs.fl.drive.hip_pitch.stiffness=9000',
    'legs.fl.drive.hip_pitch.damping=100',
    'legs.fl.drive.hip_pitch.force_limit_nm=0.18',
    'legs.fl.drive.hip_pitch.joint_friction=0.05',
    'legs.fl.drive.hip_pitch.angular_damping=0.05',
    'legs.fl.drive.hip_pitch.sign=1',
    'legs.fl.drive.knee.stiffness=10000',
    'legs.fl.drive.knee.damping=100',
    'legs.fl.drive.knee.force_limit_nm=0.18',
    'legs.fl.drive.knee.joint_friction=0.05',
    'legs.fl.drive.knee.angular_damping=0.05',
    'legs.fl.drive.knee.sign=1',
    'legs.fl.servo.goal_speed=8',
    'legs.fl.servo.goal_acc=87',
    'legs.fr.geometry.l1_m=0.05',
    'legs.fr.geometry.l2_m=0.06',
    'legs.fr.geometry.elbow_sign=1',
    'legs.fr.drive.hip_pitch.stiffness=10000',
    'legs.fr.drive.hip_pitch.damping=100',
    'legs.fr.drive.hip_pitch.force_limit_nm=0.18',
    'legs.fr.drive.hip_pitch.joint_friction=0.05',
    'legs.fr.drive.hip_pitch.angular_damping=0.05',
    'legs.fr.drive.hip_pitch.sign=1',
    'legs.fr.drive.knee.stiffness=10000',
    'legs.fr.drive.knee.damping=100',
    'legs.fr.drive.knee.force_limit_nm=0.18',
    'legs.fr.drive.knee.joint_friction=0.05',
    'legs.fr.drive.knee.angular_damping=0.05',
    'legs.fr.drive.knee.sign=1',
    'legs.fr.servo.goal_speed=8.7',
    'legs.fr.servo.goal_acc=87',
    'legs.rl.geometry.l1_m=0.05',
    'legs.rl.geometry.l2_m=0.06',
    'legs.rl.geometry.elbow_sign=1',
    'legs.rl.drive.hip_pitch.stiffness=10000',
    'legs.rl.drive.hip_pitch.damping=100',
    'legs.rl.drive.hip_pitch.force_limit_nm=0.18',
    'legs.rl.drive.hip_pitch.joint_friction=0.05',
    'legs.rl.drive.hip_pitch.angular_damping=0.05',
    'legs.rl.drive.hip_pitch.sign=1',
    'legs.rl.drive.knee.stiffness=10000',
    'legs.rl.drive.knee.damping=100',
    'legs.rl.drive.knee.force_limit_nm=0.18',
    'legs.rl.drive.knee.joint_friction=0.05',
    'legs.rl.drive.knee.angular_damping=0.05',
    'legs.rl.drive.knee.sign=1',
    'legs.rl.servo.goal_speed=8.7',
    'legs.rl.servo.goal_acc=87',
    'legs.rr.geometry.l1_m=0.05',
    'legs.rr.geometry.l2_m=0.062',
    'legs.rr.geometry.elbow_sign=1',
    'legs.rr.drive.hip_pitch.stiffness=10000',
    'legs.rr.drive.hip_pitch.damping=100',
    'legs.rr.drive.hip_pitch.force_limit_nm=0.18',
    'legs.rr.drive.hip_pitch.joint_friction=0.05',
    'legs.rr.drive.hip_pitch.angular_damping=0.05',
    'legs.rr.drive.hip_pitch.sign=1',
    'legs.rr.drive.knee.stiffness=10000',
    'legs.rr.drive.knee.damping=100',
    'legs.rr.drive.knee.force_limit_nm=0.18',
    'legs.rr.drive.knee.joint_friction=0.05',
    'legs.rr.drive.knee.angular_damping=0.05',
    'legs.rr.drive.knee.sign=1',
    'legs.rr.servo.goal_speed=8.7',
    'legs.rr.servo.goal_acc=87',
    'imu.mount.forward_m=0.01',
    'imu.mount.side_m=0',
    'imu.mount.up_m=0',
]
EXPECTED_UNIT_HASH = '55c5a02c75e0'


def _type_default_path():
    for parent in Path(__file__).resolve().parents:
        cand = parent / 'profiles' / 'quadruped' / 'default.yaml'
        if cand.is_file():
            return cand
    raise AssertionError('profiles/quadruped/default.yaml が見つかりません')


def _unit_root(tmp_path):
    path = tmp_path / 'unit.yaml'
    path.write_text(UNIT_YAML, encoding='utf-8')
    return profile.load_file(path)


def test_no_files_resolves_to_code_defaults():
    resolved, warnings = profile.resolve()
    assert warnings == []
    assert resolved['profile.unit'] == 'default'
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
    assert resolved['body.mass_kg'] == pytest.approx(0.24)
    assert resolved['legs.fl.drive.hip_pitch.stiffness'] == pytest.approx(9000.0)
    assert resolved['legs.fl.servo.goal_speed'] == pytest.approx(8.0)
    assert resolved['legs.rr.geometry.l2_m'] == pytest.approx(0.062)
    assert resolved['imu.mount.forward_m'] == pytest.approx(0.01)
    # 書いていない量は下の層（型式既定＝コード既定）のまま
    assert resolved['legs.fr.drive.hip_pitch.stiffness'] == pytest.approx(10000.0)
    assert resolved['legs.fl.geometry.l2_m'] == pytest.approx(0.06)
    assert resolved['body.neutral_hip_height_m'] == pytest.approx(0.095)
    assert profile.canonical_dump(resolved) == EXPECTED_UNIT_DUMP
    assert profile.profile_hash(resolved) == EXPECTED_UNIT_HASH


def _root_from_text(tmp_path, text):
    path = tmp_path / 'p.yaml'
    path.write_text(text, encoding='utf-8')
    return profile.load_file(path)


def test_rejects_robot_mismatch(tmp_path):
    root = _root_from_text(tmp_path, UNIT_YAML.replace('robot: quadruped', 'robot: so101'))
    with pytest.raises(ProfileError, match='profile.robot'):
        profile.resolve(None, root)


def test_rejects_unsupported_schema_version(tmp_path):
    root = _root_from_text(tmp_path, UNIT_YAML.replace('schema_version: 1', 'schema_version: 2'))
    with pytest.raises(ProfileError, match='schema_version'):
        profile.resolve(None, root)


def test_rejects_missing_profile_section(tmp_path):
    root = _root_from_text(tmp_path, '/**:\n  ros__parameters:\n    body:\n'
                                     '      mass_kg: 0.24\n')
    with pytest.raises(ProfileError, match='profile'):
        profile.resolve(None, root)


def test_rejects_layer_missing_unit(tmp_path):
    # profile 節は層ごとに robot / unit / schema_version の3つが必須（既存2機種と同一）。
    root = _root_from_text(tmp_path, UNIT_YAML.replace('      unit: unit-reconcile\n', ''))
    with pytest.raises(ProfileError, match='profile.unit'):
        profile.resolve(None, root)


def test_rejects_layer_missing_schema_version(tmp_path):
    root = _root_from_text(tmp_path, UNIT_YAML.replace('      schema_version: 1\n', ''))
    with pytest.raises(ProfileError, match='profile.schema_version'):
        profile.resolve(None, root)


def test_rejects_nonpositive_mass(tmp_path):
    root = _root_from_text(tmp_path, UNIT_YAML.replace('mass_kg: 0.24', 'mass_kg: 0.0'))
    with pytest.raises(ProfileError, match='body.mass_kg'):
        profile.resolve(None, root)


def test_rejects_invalid_elbow_sign(tmp_path):
    root = _root_from_text(
        tmp_path,
        UNIT_YAML.replace('          l2_m: 0.062\n',
                          '          l2_m: 0.062\n          elbow_sign: 0\n'))
    with pytest.raises(ProfileError, match='elbow_sign'):
        profile.resolve(None, root)


def test_rejects_invalid_drive_sign(tmp_path):
    root = _root_from_text(
        tmp_path,
        UNIT_YAML.replace('            stiffness: 9000.0\n',
                          '            stiffness: 9000.0\n            sign: 0\n'))
    with pytest.raises(ProfileError, match='sign'):
        profile.resolve(None, root)


def test_unknown_key_warns_and_is_ignored(tmp_path):
    root = _root_from_text(
        tmp_path,
        UNIT_YAML.replace('      mass_kg: 0.24\n',
                          '      mass_kg: 0.24\n      unknown_key: 1.0\n'))
    resolved, warnings = profile.resolve(None, root)
    assert any('unknown_key' in w for w in warnings)
    assert resolved['body.mass_kg'] == pytest.approx(0.24)
