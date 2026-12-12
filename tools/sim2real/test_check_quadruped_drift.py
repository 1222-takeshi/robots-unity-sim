"""ROS を使わず、合成した C++ ソースとプロファイルでドリフト検査を確かめる。"""
from pathlib import Path

import pytest

from check_quadruped_drift import DEFAULT_MINI_QUADRUPED, main

LEG_IK_HPP = """\
struct LegGeometry {
    double l1 = 50.0;  // upper link (hip -> knee)
    double l2 = 60.0;  // lower link (knee -> foot tip)
};

std::pair<double, double> inverse_kinematics(double x, double z,
                                             const LegGeometry& geo,
                                             int elbow_sign = +1);
"""

GAIT_HPP = """\
struct GaitConfig {
    double hip_height = 95.0;    // hip height = foot z (straight down) [mm]
    int elbow_sign = +1;         // knee configuration (same as leg_ik)
};
"""

STABILITY_CHECK_CPP = """\
    const double hip_x[4] = {45.0, 45.0, -45.0, -45.0};
    const double hip_y[4] = {36.0, -36.0, 36.0, -36.0};
"""


def write_mini_quadruped(root, gait_hpp=GAIT_HPP,
                         stability_cpp=STABILITY_CHECK_CPP):
    software = root / 'software'
    (software / 'tools').mkdir(parents=True)
    (software / 'leg_ik.hpp').write_text(LEG_IK_HPP, encoding='utf-8')
    (software / 'gait.hpp').write_text(gait_hpp, encoding='utf-8')
    (software / 'tools' / 'stability_check.cpp').write_text(
        stability_cpp, encoding='utf-8')
    return root


def write_profile(path, l1_m='0.050', hip_height_m='0.095',
                  front_x_m='0.045'):
    legs = ''
    for leg in ('fl', 'fr', 'rl', 'rr'):
        legs += f"""\
      {leg}:
        geometry:
          l1_m: {l1_m}
          l2_m: 0.060
          elbow_sign: 1
"""
    path.write_text(f"""\
/**:
  ros__parameters:
    body:
      hip_positions:
        front_x_m: {front_x_m}
        rear_x_m: -0.045
        left_y_m: 0.036
        right_y_m: -0.036
      neutral_hip_height_m: {hip_height_m}
    legs:
{legs}""", encoding='utf-8')
    return path


def run_check(tmp_path, **profile_kwargs):
    mini = write_mini_quadruped(tmp_path / 'mini-quadruped')
    profile = write_profile(tmp_path / 'default.yaml', **profile_kwargs)
    return main(['--profile', str(profile), '--mini-quadruped', str(mini)])


def test_no_drift_with_current_values(tmp_path, capsys):
    assert run_check(tmp_path) == 0
    out = capsys.readouterr().out
    assert 'NG' not in out
    assert out.splitlines()[-1] == 'Result: ALL PASS'


def test_detects_profile_drift(tmp_path, capsys):
    assert run_check(tmp_path, l1_m='0.055') == 1
    out = capsys.readouterr().out
    assert 'NG  legs.fl.geometry.l1_m' in out
    assert out.splitlines()[-1] == 'Result: 4 MISMATCHES'


def test_detects_cpp_drift(tmp_path, capsys):
    mini = write_mini_quadruped(
        tmp_path / 'mini-quadruped',
        gait_hpp=GAIT_HPP.replace('95.0', '90.0'))
    profile = write_profile(tmp_path / 'default.yaml')
    assert main(['--profile', str(profile),
                 '--mini-quadruped', str(mini)]) == 1
    out = capsys.readouterr().out
    assert 'NG  body.neutral_hip_height_m' in out


def test_detects_hip_position_drift(tmp_path, capsys):
    mini = write_mini_quadruped(
        tmp_path / 'mini-quadruped',
        stability_cpp=STABILITY_CHECK_CPP.replace(
            '{45.0, 45.0, -45.0, -45.0}', '{45.0, 40.0, -45.0, -45.0}'))
    profile = write_profile(tmp_path / 'default.yaml')
    assert main(['--profile', str(profile),
                 '--mini-quadruped', str(mini)]) == 1
    out = capsys.readouterr().out
    assert 'NG  body.hip_positions.front_x_m (fr)' in out
    assert 'OK  body.hip_positions.front_x_m (fl)' in out


def test_missing_input_is_an_error(tmp_path, capsys):
    profile = write_profile(tmp_path / 'default.yaml')
    assert main(['--profile', str(profile),
                 '--mini-quadruped', str(tmp_path / 'does-not-exist')]) == 2
    assert '入力エラー' in capsys.readouterr().err


def test_real_files_have_no_drift():
    if not Path(DEFAULT_MINI_QUADRUPED).is_dir():
        pytest.skip('mini-quadruped のチェックアウトが隣にない')
    assert main([]) == 0
