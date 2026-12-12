"""4脚を sim / mock / real のどれかで起動する。トピックは同じ（/joint_commands、/joint_states）。

  ros2 launch quadruped_hardware quadruped.launch.py mode:=mock
  ros2 launch quadruped_hardware quadruped.launch.py mode:=real real_enable:=true \
      max_velocity_rad_s:=1.0 calibration_file:=...

mode:=sim は Unity 側の Quadruped 資産がまだないため起動できない（Q-7 で接続する）。
mode:=real は real_enable:=true と max_velocity_rad_s:=<rad/s> がないと起動しない。
実機の接続形態は骨格では未定義のため、transport:=real はノード側で起動条件の
検査までを行い、接続は行わない（node.py の冒頭参照）。

個体プロファイル（docs/sim2real/parameter_profiles.md §7.1）: mock / real では
型式既定ファイル（profiles/quadruped/default.yaml。type_profile で変更可、
未指定なら launch ファイルの場所から上向きに探す）と個体プロファイル
（unit_profile）を parameters=[...] の順でノードへ渡す。どちらも無ければ
ノードのコード既定値（型式既定と同値）が効く。個体プロファイルを指定して
ファイルが無い場合はエラーで止まる。型式既定の自動探索が見つからない場合は
警告を出して、型式既定なしで続ける。プロファイルの数値は型を合わせて書くこと
（float の量は小数点付き、int の量は整数で）。
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch.substitutions.substitution_failure import SubstitutionFailure
from launch_ros.actions import Node

MODES = ('sim', 'mock', 'real')
TYPE_PROFILE_REL = os.path.join('profiles', 'quadruped', 'default.yaml')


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
    urdf = os.path.join(get_package_share_directory('quadruped_description'),
                        'urdf', 'quadruped.urdf')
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
        raise RuntimeError(
            'quadruped: mode:=sim has no Unity asset yet (Q-7 connects it)')
    if mode == 'real' and _cfg(context, 'real_enable').lower() not in ('true', '1', 'yes'):
        raise RuntimeError(
            'mode:=real needs real_enable:=true (the robot will move; '
            'check the area and power first)')
    max_velocity = _cfg(context, 'max_velocity_rad_s').strip()
    if mode == 'real' and not max_velocity:
        raise RuntimeError(
            'mode:=real needs max_velocity_rad_s:=<rad/s> '
            '(there is no default speed limit for real)')
    parameters = []
    actions = []
    type_arg = _cfg_opt(context, 'type_profile')
    if type_arg:
        type_profile = type_arg
    else:
        type_profile = _find_type_profile()
        if not type_profile:
            actions.append(LogInfo(
                msg='quadruped: warning: type profile not found; continuing without it'))
    if type_profile:
        parameters.append(type_profile)
    unit_profile = _cfg_opt(context, 'unit_profile')
    if unit_profile:
        if not os.path.isfile(unit_profile):
            raise RuntimeError(f'quadruped: unit_profile not found: {unit_profile}')
        parameters.append(unit_profile)
    params = {'transport': 'real' if mode == 'real' else 'mock',
              'use_sim_time': False,
              'calibration_file': _cfg(context, 'calibration_file'),
              'rate_hz': float(_cfg(context, 'rate_hz'))}
    if max_velocity:
        params['max_velocity_rad_s'] = float(max_velocity)
    if mode == 'real':
        params['real_enable'] = True
    parameters.append(params)
    return actions + [
        LogInfo(msg=f'quadruped: mode={mode}'),
        Node(package='robot_state_publisher', executable='robot_state_publisher', output='screen',
             parameters=[{'robot_description': _robot_description(), 'use_sim_time': False}]),
        Node(package='quadruped_hardware', executable='quadruped_driver',
             output='screen', parameters=parameters),
    ]


def generate_launch_description():
    default_cal = os.path.join(get_package_share_directory('quadruped_hardware'),
                               'config', 'calibration_template.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='mock', description='sim | mock | real'),
        DeclareLaunchArgument('real_enable', default_value='false',
                              description='required for mode:=real'),
        DeclareLaunchArgument('calibration_file', default_value=default_cal),
        DeclareLaunchArgument('rate_hz', default_value='50.0'),
        DeclareLaunchArgument(
            'max_velocity_rad_s', default_value='',
            description='required for mode:=real; mock uses 2.0'),
        DeclareLaunchArgument('type_profile', default_value='',
                              description='型式既定プロファイルのパス（未指定なら自動で探す）'),
        DeclareLaunchArgument('unit_profile', default_value='',
                              description='個体プロファイルのパス（絶対パス推奨）'),
        OpaqueFunction(function=_setup),
    ])
