"""2 輪車両の driver を mode で起動する。sim の Unity アセットは F2 以降（design.md 8 節）なのでまだない。

  ros2 launch sim2real_drivers diffdrive.launch.py mode:=mock
  ros2 launch sim2real_drivers diffdrive.launch.py mode:=mock unit_profile:=/path/to/unit-01.yaml

個体プロファイル（docs/sim2real/parameter_profiles.md §7.1）: 型式既定ファイル
（profiles/diffdrive/default.yaml。type_profile で変更可、未指定なら launch ファイルの
場所から上向きに探す）と個体プロファイル（unit_profile）を parameters=[...] の順で
ノードへ渡す。どちらも無ければノードのコード既定値（型式既定と同値）が効く。
個体プロファイルを指定してファイルが無い場合はエラーで止まる。型式既定の自動探索が
見つからない場合は警告を出して、型式既定なしで続ける。
プロファイルの数値は型を合わせて書くこと（float の量は gain: 1.0 のように小数点付き）。
real は実機のプロトコルが未確定（OQ-05〜07）なので、設定を検査して終了コード 1 で止まる。
"""
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

PACKAGE, EXECUTABLE, ROBOT = 'sim2real_drivers', 'diffdrive_driver', 'diffdrive'
TYPE_PROFILE_REL = os.path.join('profiles', 'diffdrive', 'default.yaml')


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


def _setup(context, *args, **kwargs):
    mode = LaunchConfiguration('mode').perform(context)
    if mode == 'sim':
        raise RuntimeError(f'{ROBOT}: mode:=sim has no Unity asset yet (F2 or later)')
    if mode == 'real':
        raise RuntimeError(f'{ROBOT}: mode:=real is refused: the real transport is not defined yet (OQ-05〜07)')
    if mode not in ('mock', 'real'):
        raise RuntimeError(f'{ROBOT}: mode must be sim|mock|real, got {mode!r}')
    parameters = []
    actions = []
    type_arg = LaunchConfiguration('type_profile').perform(context)
    if type_arg:
        type_profile = type_arg
    else:
        type_profile = _find_type_profile()
        if not type_profile:
            actions.append(LogInfo(
                msg=f'{ROBOT}: warning: type profile not found; continuing without it'))
    if type_profile:
        parameters.append(type_profile)
    unit_profile = LaunchConfiguration('unit_profile').perform(context)
    if unit_profile:
        if not os.path.isfile(unit_profile):
            raise RuntimeError(f'{ROBOT}: unit_profile not found: {unit_profile}')
        parameters.append(unit_profile)
    parameters.append({'transport': 'mock', 'use_sim_time': False,
                       'real_enable': LaunchConfiguration('real_enable').perform(context).lower() == 'true'})
    actions.append(Node(package=PACKAGE, executable=EXECUTABLE, output='screen', parameters=parameters))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='mock', description='sim | mock | real'),
        DeclareLaunchArgument('real_enable', default_value='false'),
        DeclareLaunchArgument('type_profile', default_value='',
                              description='型式既定プロファイルのパス（未指定なら自動で探す）'),
        DeclareLaunchArgument('unit_profile', default_value='',
                              description='個体プロファイルのパス（絶対パス推奨）'),
        OpaqueFunction(function=_setup),
    ])
