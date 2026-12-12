"""DriverNode がプロファイル（ドット名パラメータ）を解決し、サーボ指令特性が
バスへ届くこと（設計書 parameter_profiles.md §6・§7.1）。

コード既定＝型式既定であること、パラメータ上書きで個体プロファイル相当の
値が効くこと、不正な値は起動を止めることを、ノードを実プロセス内で作って確かめる。
"""
import pytest

rclpy = pytest.importorskip('rclpy')

from so101_hardware import node as node_mod  # noqa: E402


@pytest.fixture(autouse=True)
def ros():
    rclpy.init()
    yield
    rclpy.shutdown()


def _build(**params):
    from rclpy.node import Node
    n = node_mod.DriverNode.__new__(node_mod.DriverNode)
    # Node.__init__ にパラメータの上書きを渡して、DriverNode.__init__ と同じ手順を踏む
    orig = Node.__init__

    def init(self, name, **kw):
        orig(self, name,
             parameter_overrides=[
                 rclpy.parameter.Parameter(k, value=v)
                 for k, v in params.items()],
             **kw)
    Node.__init__ = init
    try:
        return node_mod.DriverNode()
    finally:
        Node.__init__ = orig


def test_node_defaults_resolve_type_default_profile():
    n = _build(transport='mock')
    try:
        params = n.resolved_profile
        assert params['profile.robot'] == 'so101'
        assert params['profile.unit'] == 'default'
        # 型式既定の正：damping は shoulder 2 関節だけ 400（アセットの値）
        assert params['joints.shoulder_pan.drive.damping'] == pytest.approx(400.0)
        assert params['joints.shoulder_lift.drive.damping'] == pytest.approx(400.0)
        assert params['joints.elbow_flex.drive.damping'] == pytest.approx(100.0)
        # サーボ指令特性は sts3215.py の既定がバスへ届く
        assert n.driver.bus.goal_speed == 1000
        assert n.driver.bus.goal_acc == 50
    finally:
        n.shutdown()
        n.destroy_node()


def test_node_profile_overrides_apply():
    n = _build(transport='mock', **{
        'profile.unit': 'unit-test',
        'joints.shoulder_pan.drive.damping': 350.0,
        'servo.goal_speed': 800,
        'servo.goal_acc': 40,
    })
    try:
        params = n.resolved_profile
        assert params['profile.unit'] == 'unit-test'
        assert params['joints.shoulder_pan.drive.damping'] == pytest.approx(350.0)
        # 書いていない量は既定のまま
        assert params['joints.shoulder_lift.drive.damping'] == pytest.approx(400.0)
        assert n.driver.bus.goal_speed == 800
        assert n.driver.bus.goal_acc == 40
    finally:
        n.shutdown()
        n.destroy_node()


def test_node_refuses_invalid_profile_value():
    with pytest.raises(ValueError, match='goal_speed'):
        _build(transport='mock', **{'servo.goal_speed': 3401})


def test_node_refuses_wrong_robot_profile():
    with pytest.raises(ValueError, match='profile.robot'):
        _build(transport='mock', **{'profile.robot': 'diffdrive'})
