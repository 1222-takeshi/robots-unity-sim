"""SO-101 を sim / mock / real のどれかで起動する。トピックは同じ（/joint_commands、/joint_states）。

  ros2 launch so101_hardware so101.launch.py mode:=sim   Unity（so101_unity_bringup を include）
  ros2 launch so101_hardware so101.launch.py mode:=mock                   mock ドライバ（実機なし）
  ros2 launch so101_hardware so101.launch.py mode:=real real_enable:=true \
      max_velocity_rad_s:=1.0 port:=/dev/ttyACM0 calibration_file:=...

use_sim_time は sim だけ true にできる（Unity が /clock を出すまでは false のまま。
sim_clock:=true で true）。mock と real は常に false（sim_clock:=true を渡すと起動しない）。
mock と real では use_sim_time の省略・false のみ受理する。
real は real_enable:=true と max_velocity_rad_s:=<rad/s> がないと起動しない。
停止期限の根拠文書（docs/so101/stop_deadline.md、stop_deadline_rationale_file で変更可）
が無くても起動しない（node 側で確認、R-06(f)）。

個体プロファイル（docs/sim2real/parameter_profiles.md §7.1）: mock / real では
型式既定ファイル（profiles/so101/default.yaml。type_profile で変更可、未指定なら
launch ファイルの場所から上向きに探す）と個体プロファイル（unit_profile）を
parameters=[...] の順でノードへ渡す。どちらも無ければノードのコード既定値
（型式既定と同値）が効く。個体プロファイルを指定してファイルが無い場合は
エラーで止まる。型式既定の自動探索が見つからない場合は警告を出して、
型式既定なしで続ける。プロファイルの数値は型を合わせて書くこと
（float の量は damping: 400.0 のように小数点付き、int の量は整数で）。
sim では Unity 側のローダが同じプロファイルを読むため、ここでは渡さない。
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch.substitutions.substitution_failure import SubstitutionFailure
from launch_ros.actions import Node

MODES = ('sim', 'mock', 'real')
TYPE_PROFILE_REL = os.path.join('profiles', 'so101', 'default.yaml')


def _find_type_profile():
    """launch ファイルの実パスから上向きに型式既定プロファイルを探す
    （ソース配置・symlink install・通常 install のいずれでも届く範囲で探す）。"""
    d = os.path.realpath(os.path.dirname(__file__))
    for _ in range(10):
        cand = os.path.join(d, TYPE_PROFILE_REL)
        if os.path.isfile(cand):
            return cand
        parent = os.path.dirname(d)
        if parent == d:
            break
        d = parent
    return ''


def _robot_description():
    urdf = os.path.join(get_package_share_directory('so101_description'),
                        'urdf', 'so101_new_calib.urdf')
    with open(urdf, 'r') as f:
        return f.read()


def _cfg(context, name):
    return LaunchConfiguration(name).perform(context)


def _cfg_opt(context, name):
    """任意の launch 引数。宣言が無く未設定なら空文字（_setup を直接呼ぶ
    単体テストの経路でも落ちないように。通常の起動では宣言側の既定値が効く）。"""
    try:
        return LaunchConfiguration(name).perform(context)
    except SubstitutionFailure:
        return ''


def _setup(context, *args, **kwargs):
    mode = _cfg(context, 'mode')
    if mode not in MODES:
        raise RuntimeError(f'mode must be one of {MODES}, got {mode!r}')
    if mode == 'sim':
        sim_clock = _cfg(context, 'sim_clock').lower() in ('true', '1', 'yes')
        path = os.path.join(get_package_share_directory('so101_unity_bringup'),
                            'launch', 'so101_unity.launch.py')
        return [IncludeLaunchDescription(
            PythonLaunchDescriptionSource(path),
            launch_arguments={'use_sim_time': 'true' if sim_clock else 'false'}.items())]
    if mode == 'real' and _cfg(context, 'real_enable').lower() not in ('true', '1', 'yes'):
        raise RuntimeError(
            'mode:=real needs real_enable:=true (the arm will move; '
            'check the area and power first)')
    max_velocity = _cfg(context, 'max_velocity_rad_s').strip()
    if mode == 'real' and not max_velocity:
        raise RuntimeError(
            'mode:=real needs max_velocity_rad_s:=<rad/s> '
            '(there is no default speed limit for real)')
    requested = _cfg_opt(context, 'use_sim_time').strip().lower()
    if requested not in ('', 'true', 'false'):
        raise RuntimeError('use_sim_time must be true or false')
    if requested == 'true':
        raise RuntimeError(
            f'mode:={mode} always uses the wall clock; use_sim_time:=true is refused')
    if _cfg_opt(context, 'sim_clock').lower() in ('true', '1', 'yes'):
        raise RuntimeError(
            'sim_clock:=true is only for mode:=sim; '
            f'mode:={mode} always runs with use_sim_time=false')
    parameters = []
    actions = []
    type_arg = _cfg_opt(context, 'type_profile')
    if type_arg:
        type_profile = type_arg
    else:
        type_profile = _find_type_profile()
        if not type_profile:
            actions.append(LogInfo(
                msg='so101: warning: type profile not found; continuing without it'))
    if type_profile:
        parameters.append(type_profile)
    unit_profile = _cfg_opt(context, 'unit_profile')
    if unit_profile:
        if not os.path.isfile(unit_profile):
            raise RuntimeError(f'so101: unit_profile not found: {unit_profile}')
        parameters.append(unit_profile)
    params = {'transport': 'serial' if mode == 'real' else 'mock',
              'use_sim_time': False,
              'calibration_file': _cfg(context, 'calibration_file'),
              'rate_hz': float(_cfg(context, 'rate_hz')),
              'max_velocity_rad_s': float(max_velocity or '2.0'),
              'stop_deadline_rationale_file':
                  _cfg(context, 'stop_deadline_rationale_file')}
    if mode == 'real':
        params.update({'port': _cfg(context, 'port'), 'real_enable': True})
    parameters.append(params)
    return actions + [
        LogInfo(msg=f'so101: mode={mode}'),
        Node(package='robot_state_publisher', executable='robot_state_publisher', output='screen',
             parameters=[{'robot_description': _robot_description(), 'use_sim_time': False}]),
        Node(package='so101_hardware', executable='so101_driver',
             output='screen', parameters=parameters),
    ]


def generate_launch_description():
    default_cal = os.path.join(get_package_share_directory('so101_hardware'),
                               'config', 'calibration_template.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='sim', description='sim | mock | real'),
        DeclareLaunchArgument('real_enable', default_value='false',
                              description='required for mode:=real'),
        DeclareLaunchArgument('port', default_value='/dev/ttyACM0'),
        DeclareLaunchArgument('calibration_file', default_value=default_cal),
        DeclareLaunchArgument('rate_hz', default_value='50.0'),
        DeclareLaunchArgument(
            'max_velocity_rad_s', default_value='',
            description='required for mode:=real; mock uses 2.0'),
        DeclareLaunchArgument(
            'stop_deadline_rationale_file', default_value='',
            description='stop-deadline rationale document; '
                        'empty = docs/so101/stop_deadline.md (R-06(f))'),
        DeclareLaunchArgument('sim_clock', default_value='false',
                              description='mode:=sim only: use_sim_time:=true'),
        DeclareLaunchArgument('use_sim_time', default_value='',
                              description='mock/real: only false is allowed; sim uses sim_clock'),
        DeclareLaunchArgument('type_profile', default_value='',
                              description='型式既定プロファイルのパス（未指定なら自動で探す）'),
        DeclareLaunchArgument('unit_profile', default_value='',
                              description='個体プロファイルのパス（絶対パス推奨）'),
        OpaqueFunction(function=_setup),
    ])
