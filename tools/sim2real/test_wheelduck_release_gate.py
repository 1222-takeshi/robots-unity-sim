"""wheelduck_cycle_driver の解放前到達確認（B2）の単体テスト。

判定は純粋関数 release_gate_decision（到達誤差ノルムと閾値 0.05 m の
照合、位置のみ）と、記録用の record_release_gate を対象にする。
事前登録で閾値を固定している
"""
import sys
import types
from pathlib import Path

sys.path.insert(0, str(Path(__file__).parent))

try:
    import wheelduck_cycle_driver as wd  # noqa: E402
except ImportError:
    # ROS の無い環境では、ドライバの import に必要な ROS モジュールだけを
    # スタブに差し替えて読み込む（判定ロジック自体は ROS に依存しない）。
    sys.modules.pop('wheelduck_cycle_driver', None)
    _stub_names = (
        'rclpy', 'rclpy.node', 'rosgraph_msgs', 'rosgraph_msgs.msg',
        'sensor_msgs', 'sensor_msgs.msg',
        'so101_rl_env', 'so101_rl_env.kinematics',
    )
    _saved_modules = {name: sys.modules.get(name) for name in _stub_names}
    try:
        rclpy = types.ModuleType('rclpy')
        rclpy_node = types.ModuleType('rclpy.node')

        class _Node:
            pass

        rclpy_node.Node = _Node
        rclpy.node = rclpy_node
        sys.modules['rclpy'] = rclpy
        sys.modules['rclpy.node'] = rclpy_node
        rosgraph = types.ModuleType('rosgraph_msgs')
        rosgraph_msg = types.ModuleType('rosgraph_msgs.msg')

        class _Clock:
            pass

        rosgraph_msg.Clock = _Clock
        rosgraph.msg = rosgraph_msg
        sys.modules['rosgraph_msgs'] = rosgraph
        sys.modules['rosgraph_msgs.msg'] = rosgraph_msg
        sensor = types.ModuleType('sensor_msgs')
        sensor_msg = types.ModuleType('sensor_msgs.msg')

        class _JointState:
            pass

        sensor_msg.JointState = _JointState
        sensor.msg = sensor_msg
        sys.modules['sensor_msgs'] = sensor
        sys.modules['sensor_msgs.msg'] = sensor_msg
        rl_env = types.ModuleType('so101_rl_env')
        rl_kin = types.ModuleType('so101_rl_env.kinematics')
        rl_kin.load_chain = lambda *a, **k: None
        rl_kin._axis_rotation = lambda *a, **k: None
        rl_env.kinematics = rl_kin
        sys.modules.setdefault('so101_rl_env', rl_env)
        sys.modules.setdefault('so101_rl_env.kinematics', rl_kin)
        import wheelduck_cycle_driver as wd  # noqa: E402
    finally:
        for _name, _module in _saved_modules.items():
            if _module is None:
                sys.modules.pop(_name, None)
            else:
                sys.modules[_name] = _module


TARGET_ERA_1112 = [0.055, 0.0, 0.0926]  # 試行11・12 の時代の配置目標
TARGET_NOW = [0.055, 0.0, 0.0826]       # 現行の release_center（トレイ床上面 +0.025 m）


def test_threshold_is_registered_value():
    rec = wd.release_gate_decision(TARGET_NOW, TARGET_NOW)
    assert rec['threshold_m'] == 0.05


def test_zero_error_passes():
    rec = wd.release_gate_decision(TARGET_NOW, TARGET_NOW)
    assert rec['err_norm_m'] == 0.0
    assert rec['passed'] is True


def test_trial11_continuation_would_pass():
    # 試行11 の継続（place_fix）の解放直前の実測。ノルム 18.8 mm → 成立。
    rec = wd.release_gate_decision([0.0533, 0.0186, 0.0946], TARGET_ERA_1112)
    assert abs(rec['err_norm_m'] - 0.0188) < 0.0005
    assert rec['passed'] is True


def test_trial12_continuation_would_fail():
    # 試行12 の継続（carry_fix）の解放直前の実測。ノルム 66.4 mm → 不成立。
    rec = wd.release_gate_decision([0.0615, 0.0189, 0.1559], TARGET_ERA_1112)
    assert abs(rec['err_norm_m'] - 0.0664) < 0.0005
    assert rec['passed'] is False


def test_missing_measurement_fails_closed():
    rec = wd.release_gate_decision(None, TARGET_NOW)
    assert rec['err_norm_m'] is None
    assert rec['obj_center_ros'] is None
    assert rec['passed'] is False


def test_boundary_exactly_threshold_passes():
    # 閾値ちょうど（0.05 m 以下は成立）。浮動小数の表現誤差を避けるため
    # 原点を目標にして構成する。
    rec = wd.release_gate_decision([0.05, 0.0, 0.0], [0.0, 0.0, 0.0])
    assert rec['err_norm_m'] == 0.05
    assert rec['passed'] is True


class _FakeNode:
    def __init__(self, legs):
        self.results = {'legs': legs}


def test_decision_is_position_only_despite_settle_failure():
    # 静定未達の配置 leg でも、位置が目標どおりなら成立する（判断点②）。
    # 静定の記録は照合用に一緒に残る。
    node = _FakeNode([{'leg': 'place', 'settled': False,
                       'final_joint_err_rad': 0.0207}])
    rec = wd.record_release_gate(node, TARGET_NOW, TARGET_NOW, 'place')
    assert rec['passed'] is True
    assert rec['place_leg'] == 'place'
    assert rec['place_settled'] is False
    assert rec['place_final_joint_err_rad'] == 0.0207


def test_record_gate_failure_keeps_settle_record():
    node = _FakeNode([{'leg': 'place', 'settled': True,
                       'final_joint_err_rad': 0.003}])
    obj = [TARGET_NOW[0], TARGET_NOW[1], TARGET_NOW[2] + 0.08]
    rec = wd.record_release_gate(node, obj, TARGET_NOW, 'place')
    assert rec['passed'] is False
    assert rec['place_settled'] is True


def test_record_gate_missing_measurement_fails_closed():
    # 実測が得られない場合（None）の記録形。本体・継続の両経路の
    # fail-closed 分岐はこの記録で保持・停止する（事前登録 §6）。
    node = _FakeNode([{'leg': 'place', 'settled': False,
                       'final_joint_err_rad': 0.0149}])
    rec = wd.record_release_gate(node, None, TARGET_NOW, 'place')
    assert rec['passed'] is False
    assert rec['err_norm_m'] is None
    assert rec['obj_center_ros'] is None
    assert rec['place_settled'] is False
    assert rec['place_final_joint_err_rad'] == 0.0149
