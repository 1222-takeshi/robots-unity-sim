"""アクションサーバごとの担当関節の検査（rclpy が使えるときだけ）。

サーバの生成だけを記録用に差し替え、ノードが各サーバへ渡した goal_callback を
直接呼ぶ。ゴールは実行されないので、/joint_states やタイムアウト待ちは要らない。
"""
import sys
from types import ModuleType, SimpleNamespace

import pytest

rclpy = pytest.importorskip('rclpy')

from rclpy.action import GoalResponse  # noqa: E402
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint  # noqa: E402


def _import_bridge_node():
    """control_msgs が無ければ、読み込みの間だけ代用モジュールを入れる。

    CI の標準イメージ（docker/ros-jazzy）には control_msgs が無く、共用なので
    イメージは変えない。サーバは差し替え、受付はアクション型を使わないので、
    名前があれば足りる。
    """
    try:
        import control_msgs.action  # noqa: F401
    except ModuleNotFoundError as e:
        if e.name != 'control_msgs':
            raise   # 入っているのに壊れている場合は、代用で隠さない
        action = ModuleType('control_msgs.action')
        action.FollowJointTrajectory = object
        sys.modules['control_msgs'] = ModuleType('control_msgs')
        sys.modules['control_msgs.action'] = action
        try:
            from so101_trajectory_bridge import bridge_node
        finally:
            # 代用も、代用で読んだ bridge_node も他のテストに見せない
            del sys.modules['control_msgs'], sys.modules['control_msgs.action']
            sys.modules.pop('so101_trajectory_bridge.bridge_node', None)
            package = sys.modules.get('so101_trajectory_bridge')
            if hasattr(package, 'bridge_node'):
                del package.bridge_node
    else:
        from so101_trajectory_bridge import bridge_node
    return bridge_node


bridge_node = _import_bridge_node()

# 期待する割当は docs/so101/moveit_interface.md のもの（実装の定数は参照しない）
ARM = ['shoulder_pan', 'shoulder_lift', 'elbow_flex', 'wrist_flex', 'wrist_roll']
GRIPPER = ['gripper']


@pytest.fixture
def goal_callbacks(monkeypatch):
    callbacks = {}   # action name -> goal_callback

    def record(node, action_type, action_name, **kwargs):
        callbacks[action_name] = kwargs['goal_callback']

    monkeypatch.setattr(bridge_node, 'ActionServer', record)
    rclpy.init()
    try:
        node = bridge_node.TrajectoryBridge()
        yield callbacks
        node.destroy_node()
    finally:
        rclpy.shutdown()


def _send(callbacks, controller, names, with_point=True):
    # 受付が読むのは trajectory だけ
    goal = SimpleNamespace(trajectory=JointTrajectory(joint_names=names))
    if with_point:
        goal.trajectory.points = [JointTrajectoryPoint(positions=[0.0] * len(names))]
    return callbacks[f'{controller}/follow_joint_trajectory'](goal)


@pytest.mark.parametrize('controller, names', [
    ('arm_controller', ARM),
    ('arm_controller', ['elbow_flex', 'shoulder_pan']),   # 部分集合、順不同
    ('gripper_controller', GRIPPER),
])
def test_accepts_its_own_joints(goal_callbacks, controller, names):
    assert _send(goal_callbacks, controller, names) == GoalResponse.ACCEPT


@pytest.mark.parametrize('controller, names', [
    ('arm_controller', GRIPPER),
    ('arm_controller', ARM + GRIPPER),
    ('arm_controller', ['shoulder_pan', 'unknown']),
    ('arm_controller', []),
    ('gripper_controller', ARM),
    ('gripper_controller', ['shoulder_pan']),
    ('gripper_controller', GRIPPER + ['shoulder_pan']),
    ('gripper_controller', ['unknown']),
    ('gripper_controller', []),
])
def test_rejects_other_joint_names(goal_callbacks, controller, names):
    assert _send(goal_callbacks, controller, names) == GoalResponse.REJECT


@pytest.mark.parametrize('controller, names', [
    ('arm_controller', ARM),
    ('gripper_controller', GRIPPER),
])
def test_rejects_an_empty_trajectory(goal_callbacks, controller, names):
    result = _send(goal_callbacks, controller, names, with_point=False)
    assert result == GoalResponse.REJECT


@pytest.mark.parametrize('controller, names, short_positions', [
    ('arm_controller', ['elbow_flex', 'shoulder_pan'], [0.0]),
    ('gripper_controller', GRIPPER, []),
])
def test_rejects_a_point_with_too_few_positions(
        goal_callbacks, controller, names, short_positions):
    goal = SimpleNamespace(trajectory=JointTrajectory(
        joint_names=names,
        points=[
            JointTrajectoryPoint(positions=[0.0] * len(names)),
            JointTrajectoryPoint(positions=short_positions),
        ],
    ))
    assert goal_callbacks[f'{controller}/follow_joint_trajectory'](goal) == GoalResponse.REJECT


@pytest.mark.parametrize('controller, names', [
    ('arm_controller', ['elbow_flex', 'elbow_flex']),
    ('arm_controller', ARM + ['shoulder_pan']),
    ('gripper_controller', GRIPPER + GRIPPER),
])
def test_rejects_duplicate_joint_names(goal_callbacks, controller, names):
    assert _send(goal_callbacks, controller, names) == GoalResponse.REJECT


@pytest.mark.parametrize('controller, names, extra_positions', [
    ('arm_controller', ['elbow_flex', 'shoulder_pan'], [0.0, 0.0, 0.0]),
    ('arm_controller', ARM, [0.0] * 6),
    ('gripper_controller', GRIPPER, [0.0, 0.0]),
])
def test_rejects_a_point_with_extra_positions(
        goal_callbacks, controller, names, extra_positions):
    goal = SimpleNamespace(trajectory=JointTrajectory(
        joint_names=names,
        points=[
            JointTrajectoryPoint(positions=[0.0] * len(names)),
            JointTrajectoryPoint(positions=extra_positions),
        ],
    ))
    assert goal_callbacks[f'{controller}/follow_joint_trajectory'](goal) == GoalResponse.REJECT
