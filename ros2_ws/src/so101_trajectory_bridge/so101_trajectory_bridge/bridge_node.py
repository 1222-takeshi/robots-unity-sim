"""MoveIt の軌道を、既存ドライバのトピック契約につなぐ受け口。

MoveIt（moveit_simple_controller_manager）からは FollowJointTrajectory
（control_msgs）のアクションサーバとして見える。受け取った軌道を
50 Hz で補間しながら /joint_commands（sensor_msgs/JointState, rad）へ流し、
/joint_states で到達を確認してゴールの成否を返す。

この受け口はドライバの mode（sim / mock / real）を知らない。後ろのドライバを
差し替えても計画側は無変更で済む。安全の仕組みはドライバ側にある
（較正チェック、範囲チェック、速度上限、指令の鮮度期限）ので、ここでは
迂回せず、指令をそのまま契約どおりに流すだけにする。設計の詳細は
docs/so101/moveit_interface.md。

アクションサーバは2つ:
  /arm_controller/follow_joint_trajectory      アーム5関節
  /gripper_controller/follow_joint_trajectory  グリッパ1関節
同時に実行できるゴールは1つだけ（もう一方は待たずに中断で返す）。
指令は常に関節6つ全部の目標として送る（対象外の関節は直前の目標を保持）。
"""
import functools
import threading
import time

import rclpy
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState

from so101_trajectory_bridge.interpolate import interpolate

JOINT_NAMES = ['shoulder_pan', 'shoulder_lift', 'elbow_flex',
               'wrist_flex', 'wrist_roll', 'gripper']

# URDF (so101_new_calib.urdf) の位置制限。受け口側の最後の砦として指令を
# この範囲に丸める（通常の経路では MoveIt の joint_limits とドライバ側の
# 範囲チェックが先に効くので、ここに引っかかることはない想定）。
JOINT_LIMITS = {
    'shoulder_pan': (-1.91986, 1.91986),
    'shoulder_lift': (-1.74533, 1.74533),
    'elbow_flex': (-1.69, 1.69),
    'wrist_flex': (-1.65806, 1.65806),
    'wrist_roll': (-2.74385, 2.84121),
    'gripper': (-0.174533, 1.74533),
}

CONTROLLERS = {
    'arm_controller': ['shoulder_pan', 'shoulder_lift', 'elbow_flex',
                       'wrist_flex', 'wrist_roll'],
    'gripper_controller': ['gripper'],
}


class ActionProtocolGroup(MutuallyExclusiveCallbackGroup):

    def __init__(self, on_complete):
        super().__init__()
        self._on_complete = on_complete

    def ending_execution(self, entity):
        try:
            self._on_complete()
        finally:
            super().ending_execution(entity)


class TrajectoryBridge(Node):

    def __init__(self):
        super().__init__('so101_trajectory_bridge')
        self.declare_parameter('commands_topic', '/joint_commands')
        self.declare_parameter('states_topic', '/joint_states')
        self.declare_parameter('publish_rate_hz', 50.0)
        self.declare_parameter('default_goal_tolerance_rad', 0.01)
        self.declare_parameter('settle_time_s', 0.3)
        self.declare_parameter('goal_timeout_margin_s', 15.0)

        self._rate = float(self.get_parameter('publish_rate_hz').value)
        self._tol_default = float(self.get_parameter('default_goal_tolerance_rad').value)
        self._settle_s = float(self.get_parameter('settle_time_s').value)
        self._timeout_margin = float(self.get_parameter('goal_timeout_margin_s').value)

        self._states = {}          # joint name -> 現在位置 [rad]
        self._commanded = {}       # joint name -> 直前に送った目標 [rad]
        self._states_lock = threading.Lock()
        self._exec_lock = threading.Lock()   # 同時に1ゴールだけ実行する
        self._lifecycle_lock = threading.Condition(threading.Lock())
        self._cancel_pending = {}
        self._stopping = False

        self._pub = self.create_publisher(
            JointState, self.get_parameter('commands_topic').value, 10)
        self.create_subscription(
            JointState, self.get_parameter('states_topic').value,
            self._on_states, 10)

        # Jazzy acknowledges a goal before scheduling its worker. Serialize that
        # scheduling and cancel handling. The worker is a separate executor task.
        group = ActionProtocolGroup(self._finish_action_callback)
        self._servers = []
        for controller, joints in CONTROLLERS.items():
            self._servers.append(ActionServer(
                self, FollowJointTrajectory,
                f'{controller}/follow_joint_trajectory',
                execute_callback=self._execute,
                goal_callback=functools.partial(
                    self._on_goal, controller, joints),
                cancel_callback=self._on_cancel,
                callback_group=group))
        self.get_logger().info(
            'trajectory bridge ready: ' +
            ', '.join(f'/{c}/follow_joint_trajectory' for c in CONTROLLERS))

    # -- 状態の保持 ------------------------------------------------------
    def _on_states(self, msg):
        with self._states_lock:
            for name, pos in zip(msg.name, msg.position):
                self._states[name] = float(pos)
                self._commanded.setdefault(name, float(pos))

    def _current(self, name):
        with self._states_lock:
            return self._states.get(name)

    # -- アクションの入口 -------------------------------------------------
    def _on_goal(self, controller, joints, goal_request):
        """そのコントローラの担当関節（の一部か全部）への軌道だけを受ける。"""
        names = list(goal_request.trajectory.joint_names)
        if not names or any(n not in joints for n in names):
            self.get_logger().warn(
                f'rejecting goal: bad joint names {names} for {controller}')
            return GoalResponse.REJECT
        if len(set(names)) != len(names):
            self.get_logger().warn(
                f'rejecting goal: duplicate joint names {names} for {controller}')
            return GoalResponse.REJECT
        if not goal_request.trajectory.points:
            self.get_logger().warn(
                f'rejecting goal: empty trajectory for {controller}')
            return GoalResponse.REJECT
        for index, point in enumerate(goal_request.trajectory.points):
            if len(point.positions) < len(names):
                self.get_logger().warn(
                    f'rejecting goal: too few positions at point {index} for {controller}')
                return GoalResponse.REJECT
            if len(point.positions) > len(names):
                self.get_logger().warn(
                    f'rejecting goal: too many positions at point {index} for {controller}')
                return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def _on_cancel(self, goal_handle):
        with self._lifecycle_lock:
            if self._stopping or not goal_handle.is_active:
                return CancelResponse.REJECT
            # The two servers can accept the same client-supplied UUID.
            self._cancel_pending[id(goal_handle)] = True
            return CancelResponse.ACCEPT

    def _finish_action_callback(self):
        with self._lifecycle_lock:
            if self._cancel_pending:
                # One protocol callback runs at a time. Its cancel transitions
                # have finished, including any that the action server rejected.
                for goal_key in self._cancel_pending:
                    self._cancel_pending[goal_key] = False
                self._lifecycle_lock.notify_all()

    def stop_execution(self):
        with self._lifecycle_lock:
            self._stopping = True
            self._lifecycle_lock.notify_all()

    # -- 実行 -------------------------------------------------------------
    def _execute(self, goal_handle):
        result = FollowJointTrajectory.Result()
        goal_key = id(goal_handle)
        owns_execution = self._exec_lock.acquire(blocking=False)
        try:
            if owns_execution:
                terminal = self._execute_locked(goal_handle, goal_key, result)
            else:
                terminal = goal_handle.abort
                result.error_code = FollowJointTrajectory.Result.INVALID_GOAL
                result.error_string = 'another trajectory is already executing'
            with self._lifecycle_lock:
                if self._cancel_pending.get(goal_key):
                    # This worker has finished publishing. Free the shared slot
                    # before waiting for Jazzy to finish its protocol callback.
                    if owns_execution:
                        self._exec_lock.release()
                        owns_execution = False
                    self._lifecycle_lock.wait_for(
                        lambda: self._stopping or not self._cancel_pending.get(goal_key))
                if not self.context.ok() or not goal_handle.is_active:
                    return result
                if goal_handle.is_cancel_requested:
                    goal_handle.canceled()
                    result.error_code = FollowJointTrajectory.Result.SUCCESSFUL
                    result.error_string = 'canceled'
                elif self._stopping or goal_key in self._cancel_pending:
                    goal_handle.abort()
                    result.error_code = FollowJointTrajectory.Result.INVALID_GOAL
                    result.error_string = ('bridge shutting down' if self._stopping
                                           else 'cancel transition failed')
                else:
                    terminal()
                return result
        finally:
            with self._lifecycle_lock:
                self._cancel_pending.pop(goal_key, None)
            if owns_execution:
                self._exec_lock.release()

    def _execute_locked(self, goal_handle, goal_key, result):
        traj = goal_handle.request.trajectory
        names = list(traj.joint_names)
        points = []
        for pt in traj.points:
            t = pt.time_from_start.sec + pt.time_from_start.nanosec * 1e-9
            pos = {n: float(pt.positions[i]) for i, n in enumerate(names)}
            points.append((t, pos))
        points.sort(key=lambda x: x[0])
        duration = points[-1][0]
        final = points[-1][1]

        # ゴール公差: 指令にあればそれを使い、無ければパラメータの既定値
        tol = self._tol_default
        for gt in goal_handle.request.goal_tolerance:
            if gt.position > 0:
                tol = max(tol, gt.position)

        period = 1.0 / self._rate
        start = time.monotonic()
        settled_since = None
        deadline = start + duration + self._timeout_margin

        while True:
            now = time.monotonic()
            elapsed = now - start
            if now > deadline:
                result.error_code = FollowJointTrajectory.Result.GOAL_TOLERANCE_VIOLATED
                result.error_string = (
                    f'goal tolerance {tol:.4f} rad not reached within '
                    f'{duration + self._timeout_margin:.1f} s')
                return goal_handle.abort

            target = interpolate(points, names, elapsed)
            with self._lifecycle_lock:
                if self._stopping or not self.context.ok() or goal_key in self._cancel_pending:
                    return None
                self._publish_command(target)

            # フィードバックと到達判定
            fb = FollowJointTrajectory.Feedback()
            fb.header.stamp = self.get_clock().now().to_msg()
            fb.joint_names = names
            fb.desired.positions = [target[n] for n in names]
            actual = [self._current(n) for n in names]
            if all(a is not None for a in actual):
                fb.actual.positions = actual
                fb.error.positions = [target[n] - a for n, a in zip(names, actual)]
                goal_handle.publish_feedback(fb)
                if elapsed >= duration:
                    err = max(abs(final[n] - self._current(n)) for n in names)
                    if err <= tol:
                        if settled_since is None:
                            settled_since = now
                        elif now - settled_since >= self._settle_s:
                            result.error_code = FollowJointTrajectory.Result.SUCCESSFUL
                            result.error_string = (
                                f'reached: max error {err:.4f} rad '
                                f'(tolerance {tol:.4f})')
                            return goal_handle.succeed
                    else:
                        settled_since = None
            time.sleep(period)

    def _publish_command(self, target):
        """対象関節の目標を更新し、6関節すべての目標を /joint_commands へ送る。"""
        with self._states_lock:
            for name, pos in target.items():
                lo, hi = JOINT_LIMITS[name]
                self._commanded[name] = min(max(float(pos), lo), hi)
            msg = JointState()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.name = list(JOINT_NAMES)
            msg.position = [self._commanded.get(n, 0.0) for n in JOINT_NAMES]
        self._pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = TrajectoryBridge()
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.stop_execution()
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
