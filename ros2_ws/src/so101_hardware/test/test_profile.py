"""個体プロファイルの解決（設計書 parameter_profiles.md §6・§7.1・§8）。

Unity 側ローダ（SO101ProfileResolver）と同じ入力からは同じ有効値・同じ
正規化ダンプ・同じハッシュが得られることを、両側で共有するゴールデン値で固定する。
ゴールデン値は unity/Assets/Robots/SO101/Tests/Editor/SO101ProfileTests.cs
の Reconcile_* テストと同じものを使う（どちらかを変えたら両方を直す）。
"""
from pathlib import Path

import pytest

from so101_hardware import profile
from so101_hardware.profile import ProfileError

# Unity 側テストと共有する個体プロファイルのフィクスチャ（文面まで同一に保つ）。
UNIT_YAML = """\
/**:
  ros__parameters:
    profile:
      robot: so101
      unit: unit-reconcile
      schema_version: 1
    joints:
      shoulder_pan:
        drive:
          damping: 350.0
      elbow_flex:
        drive:
          stiffness: 8000.0
      gripper:
        drive:
          sign: -1
    servo:
      goal_speed: 800
"""

EXPECTED_DEFAULT_DUMP = [
    'profile.robot=so101',
    'profile.unit=default',
    'profile.schema_version=1',
    'joints.shoulder_pan.drive.stiffness=10000',
    'joints.shoulder_pan.drive.damping=400',
    'joints.shoulder_pan.drive.force_limit_nm=10',
    'joints.shoulder_pan.drive.joint_friction=0.05',
    'joints.shoulder_pan.drive.angular_damping=0.05',
    'joints.shoulder_pan.drive.sign=1',
    'joints.shoulder_lift.drive.stiffness=40000',
    'joints.shoulder_lift.drive.damping=400',
    'joints.shoulder_lift.drive.force_limit_nm=10',
    'joints.shoulder_lift.drive.joint_friction=0.05',
    'joints.shoulder_lift.drive.angular_damping=0.05',
    'joints.shoulder_lift.drive.sign=1',
    'joints.elbow_flex.drive.stiffness=10000',
    'joints.elbow_flex.drive.damping=100',
    'joints.elbow_flex.drive.force_limit_nm=10',
    'joints.elbow_flex.drive.joint_friction=0.05',
    'joints.elbow_flex.drive.angular_damping=0.05',
    'joints.elbow_flex.drive.sign=1',
    'joints.wrist_flex.drive.stiffness=10000',
    'joints.wrist_flex.drive.damping=100',
    'joints.wrist_flex.drive.force_limit_nm=10',
    'joints.wrist_flex.drive.joint_friction=0.05',
    'joints.wrist_flex.drive.angular_damping=0.05',
    'joints.wrist_flex.drive.sign=1',
    'joints.wrist_roll.drive.stiffness=10000',
    'joints.wrist_roll.drive.damping=100',
    'joints.wrist_roll.drive.force_limit_nm=10',
    'joints.wrist_roll.drive.joint_friction=0.05',
    'joints.wrist_roll.drive.angular_damping=0.05',
    'joints.wrist_roll.drive.sign=1',
    'joints.gripper.drive.stiffness=10000',
    'joints.gripper.drive.damping=100',
    'joints.gripper.drive.force_limit_nm=10',
    'joints.gripper.drive.joint_friction=0.05',
    'joints.gripper.drive.angular_damping=0.05',
    'joints.gripper.drive.sign=1',
    'servo.goal_speed=1000',
    'servo.goal_acc=50',
]
EXPECTED_DEFAULT_HASH = 'def19c8f6c18'

EXPECTED_UNIT_DUMP = [
    'profile.robot=so101',
    'profile.unit=unit-reconcile',
    'profile.schema_version=1',
    'joints.shoulder_pan.drive.stiffness=10000',
    'joints.shoulder_pan.drive.damping=350',
    'joints.shoulder_pan.drive.force_limit_nm=10',
    'joints.shoulder_pan.drive.joint_friction=0.05',
    'joints.shoulder_pan.drive.angular_damping=0.05',
    'joints.shoulder_pan.drive.sign=1',
    'joints.shoulder_lift.drive.stiffness=40000',
    'joints.shoulder_lift.drive.damping=400',
    'joints.shoulder_lift.drive.force_limit_nm=10',
    'joints.shoulder_lift.drive.joint_friction=0.05',
    'joints.shoulder_lift.drive.angular_damping=0.05',
    'joints.shoulder_lift.drive.sign=1',
    'joints.elbow_flex.drive.stiffness=8000',
    'joints.elbow_flex.drive.damping=100',
    'joints.elbow_flex.drive.force_limit_nm=10',
    'joints.elbow_flex.drive.joint_friction=0.05',
    'joints.elbow_flex.drive.angular_damping=0.05',
    'joints.elbow_flex.drive.sign=1',
    'joints.wrist_flex.drive.stiffness=10000',
    'joints.wrist_flex.drive.damping=100',
    'joints.wrist_flex.drive.force_limit_nm=10',
    'joints.wrist_flex.drive.joint_friction=0.05',
    'joints.wrist_flex.drive.angular_damping=0.05',
    'joints.wrist_flex.drive.sign=1',
    'joints.wrist_roll.drive.stiffness=10000',
    'joints.wrist_roll.drive.damping=100',
    'joints.wrist_roll.drive.force_limit_nm=10',
    'joints.wrist_roll.drive.joint_friction=0.05',
    'joints.wrist_roll.drive.angular_damping=0.05',
    'joints.wrist_roll.drive.sign=1',
    'joints.gripper.drive.stiffness=10000',
    'joints.gripper.drive.damping=100',
    'joints.gripper.drive.force_limit_nm=10',
    'joints.gripper.drive.joint_friction=0.05',
    'joints.gripper.drive.angular_damping=0.05',
    'joints.gripper.drive.sign=-1',
    'servo.goal_speed=800',
    'servo.goal_acc=50',
]
EXPECTED_UNIT_HASH = '2b870cdf903d'


def _type_default_path():
    """リポジトリ直下の型式既定プロファイルを、このファイルから上向きに探す。"""
    d = Path(__file__).resolve()
    for parent in d.parents:
        cand = parent / 'profiles' / 'so101' / 'default.yaml'
        if cand.is_file():
            return cand
    raise AssertionError('profiles/so101/default.yaml が見つかりません')


def _load_type_default():
    return profile.load_file(str(_type_default_path()))


def test_type_default_file_matches_code_defaults():
    resolved, warnings = profile.resolve(_load_type_default(), None)
    assert warnings == []
    assert resolved == profile.DEFAULTS
    assert profile.canonical_dump(resolved) == EXPECTED_DEFAULT_DUMP
    assert profile.profile_hash(resolved) == EXPECTED_DEFAULT_HASH


def test_code_defaults_only():
    resolved, warnings = profile.resolve(None, None)
    assert warnings == []
    assert profile.canonical_dump(resolved) == EXPECTED_DEFAULT_DUMP
    assert profile.profile_hash(resolved) == EXPECTED_DEFAULT_HASH


def test_unit_profile_overrides_only_specified_keys(tmp_path):
    unit_path = tmp_path / 'unit.yaml'
    unit_path.write_text(UNIT_YAML, encoding='utf-8')
    resolved, warnings = profile.resolve(
        _load_type_default(), profile.load_file(str(unit_path)))
    assert warnings == []
    assert resolved['profile.unit'] == 'unit-reconcile'
    assert resolved['joints.shoulder_pan.drive.damping'] == pytest.approx(350.0)
    assert resolved['joints.elbow_flex.drive.stiffness'] == pytest.approx(8000.0)
    assert resolved['joints.gripper.drive.sign'] == -1
    assert resolved['servo.goal_speed'] == 800
    # 書いていない量は下の層のまま
    assert resolved['joints.shoulder_lift.drive.damping'] == pytest.approx(400.0)
    assert resolved['servo.goal_acc'] == 50
    assert profile.canonical_dump(resolved) == EXPECTED_UNIT_DUMP
    assert profile.profile_hash(resolved) == EXPECTED_UNIT_HASH


def _resolve_text(tmp_path, text):
    path = tmp_path / 'unit.yaml'
    path.write_text(text, encoding='utf-8')
    return profile.resolve(None, profile.load_file(str(path)))


def test_rejects_robot_mismatch(tmp_path):
    with pytest.raises(ProfileError, match='profile.robot'):
        _resolve_text(tmp_path, UNIT_YAML.replace('robot: so101', 'robot: diffdrive'))


def test_rejects_unsupported_schema_version(tmp_path):
    with pytest.raises(ProfileError, match='schema_version'):
        _resolve_text(tmp_path, UNIT_YAML.replace('schema_version: 1', 'schema_version: 2'))


def test_rejects_missing_profile_section(tmp_path):
    text = '/**:\n  ros__parameters:\n    servo:\n      goal_speed: 800\n'
    with pytest.raises(ProfileError, match='profile'):
        _resolve_text(tmp_path, text)


def test_rejects_layer_missing_unit(tmp_path):
    # 層ごとに profile の3キーが揃っていることを要求する（Unity 側と同一の要件）
    text = UNIT_YAML.replace('      unit: unit-reconcile\n', '')
    with pytest.raises(ProfileError, match='profile.unit'):
        _resolve_text(tmp_path, text)


def test_rejects_negative_damping(tmp_path):
    with pytest.raises(ProfileError, match='damping'):
        _resolve_text(tmp_path, UNIT_YAML.replace('damping: 350.0', 'damping: -1.0'))


def test_rejects_invalid_sign(tmp_path):
    text = UNIT_YAML.replace('damping: 350.0', 'sign: 2')
    with pytest.raises(ProfileError, match='sign'):
        _resolve_text(tmp_path, text)


def test_rejects_goal_speed_out_of_range(tmp_path):
    with pytest.raises(ProfileError, match='goal_speed'):
        _resolve_text(tmp_path, UNIT_YAML.replace('goal_speed: 800', 'goal_speed: 3401'))


def test_unknown_key_warns_but_resolves(tmp_path):
    text = UNIT_YAML.replace(
        '    servo:\n',
        '      elbow:\n        drive:\n          stiffness: 1.0\n    servo:\n')
    _, warnings = _resolve_text(tmp_path, text)
    assert any('elbow' in w for w in warnings)
