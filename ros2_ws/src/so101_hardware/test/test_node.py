"""ノードの起動（rclpy が使えるときだけ）。実機のポートは開かない。"""
import time

import pytest

rclpy = pytest.importorskip('rclpy')

from so101_hardware import node as node_mod  # noqa: E402
from so101_hardware.driver import IoStallError, MissingServoError  # noqa: E402


@pytest.fixture(autouse=True)
def ros():
    rclpy.init()
    yield
    rclpy.shutdown()


def _make(**params):
    overrides = [rclpy.parameter.Parameter(k, value=v) for k, v in params.items()]
    return node_mod.DriverNode.__new__(node_mod.DriverNode), overrides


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


def test_node_refuses_to_start_when_a_servo_id_does_not_answer():
    with pytest.raises(MissingServoError) as e:
        _build(transport='mock', mock_missing_ids=[4])
    assert e.value.missing == [4]


def test_node_starts_with_mock_and_publishes_joint_states():
    n = _build(transport='mock')
    try:
        got = []
        from sensor_msgs.msg import JointState
        n.create_subscription(JointState, '/joint_states', got.append, 10)
        for _ in range(30):
            rclpy.spin_once(n, timeout_sec=0.05)
        assert got and got[-1].name == [
            'shoulder_pan', 'shoulder_lift', 'elbow_flex', 'wrist_flex',
            'wrist_roll', 'gripper']
        assert len(got[-1].position) == 6 and len(got[-1].velocity) == 6
    finally:
        n.shutdown()
        n.destroy_node()


def test_node_stops_publishing_a_joint_that_stopped_answering():
    n = _build(transport='mock')
    try:
        got = []
        from sensor_msgs.msg import JointState
        n.create_subscription(JointState, '/joint_states', got.append, 10)
        for _ in range(10):
            rclpy.spin_once(n, timeout_sec=0.05)
        assert got and len(got[-1].name) == 6
        n.driver.bus.transport.missing.add(2)   # shoulder_lift の通信断
        got.clear()
        for _ in range(20):
            rclpy.spin_once(n, timeout_sec=0.05)
        assert got
        for m in got:   # 前回値を新しい時刻で配信しない: 読めた関節だけ
            assert ('shoulder_lift' not in m.name
                    and len(m.name) == len(m.position) == len(m.velocity) == 5)
    finally:
        n.shutdown()
        n.destroy_node()


def test_serial_transport_needs_real_enable():
    with pytest.raises(ValueError, match='real_enable'):
        _build(transport='serial')


def test_serial_transport_refuses_an_uncalibrated_file_even_when_enabled():
    with pytest.raises(ValueError, match='calibrated'):
        _build(transport='serial', real_enable=True)


def test_unknown_transport_is_rejected():
    with pytest.raises(ValueError, match='transport'):
        _build(transport='usb')


def test_node_discards_a_command_with_a_stale_stamp():
    n = _build(transport='mock')
    try:
        from rclpy.duration import Duration
        from sensor_msgs.msg import JointState
        names = ['shoulder_pan', 'shoulder_lift', 'elbow_flex', 'wrist_flex',
                 'wrist_roll', 'gripper']
        stale = JointState()
        stale.name, stale.position = names, [0.5] * 6
        # 2 s 前の stamp
        stale.header.stamp = (n.get_clock().now() - Duration(seconds=2.0)).to_msg()
        n._on_command(stale)
        assert n.driver.target == {} and n.driver.last_cmd_t is None
        for _ in range(10):
            n._tick()
        assert not n.driver.torque_on   # 古い指令ではトルクは入らないし、書く目標も変わらない
        fresh = JointState()
        fresh.name, fresh.position = names, [0.5] * 6
        fresh.header.stamp = n.get_clock().now().to_msg()
        n._on_command(fresh)
        assert set(n.driver.target) == set(names)
    finally:
        n.shutdown()
        n.destroy_node()


def test_node_discards_a_command_without_a_stamp():
    n = _build(transport='mock')
    try:
        from sensor_msgs.msg import JointState
        msg = JointState()   # header.stamp は 0（未設定）: 鮮度を確かめられない
        msg.name, msg.position = ['gripper'], [0.5]
        n._on_command(msg)
        assert n.driver.target == {} and n.driver.last_cmd_t is None
    finally:
        n.shutdown()
        n.destroy_node()


# R-06(b): 実機（serial）は、速度上限 max_velocity_rad_s が明示されないと起動しない。mock は既定値で動く。
@pytest.fixture
def calibrated_file(tmp_path):
    src = node_mod.default_calibration()
    path = tmp_path / 'calibration_true.yaml'
    path.write_text(open(src).read().replace('calibrated: false', 'calibrated: true'))
    return str(path)


def test_real_rejects_a_string_calibrated_flag(tmp_path, rationale_file):
    template = open(node_mod.default_calibration()).read()
    assert 'calibrated: false' in template.splitlines()
    path = tmp_path / 'calibration_string.yaml'
    path.write_text(template.replace('calibrated: false\n', 'calibrated: "false"\n', 1))
    with pytest.raises(ValueError, match='calibrated'):
        _build(transport='serial', real_enable=True, calibration_file=str(path),
               port=str(tmp_path / 'missing_port'), max_velocity_rad_s=1.0,
               stop_deadline_rationale_file=rationale_file)


def test_real_refuses_to_start_without_an_explicit_max_velocity(calibrated_file):
    with pytest.raises(ValueError, match='max_velocity_rad_s'):
        _build(transport='serial', real_enable=True,
               calibration_file=calibrated_file, port='/dev/null')


def test_real_exits_with_code_1_and_names_the_missing_limit(calibrated_file):
    import subprocess
    import sys
    r = subprocess.run(
        [sys.executable, '-m', 'so101_hardware.node', '--ros-args', '-p',
         'transport:=serial', '-p', 'real_enable:=true',
         '-p', f'calibration_file:={calibrated_file}', '-p', 'port:=/dev/null'],
        capture_output=True, text=True, timeout=60)
    assert r.returncode == 1, r.stderr
    assert 'max_velocity_rad_s' in r.stderr


def test_real_with_an_explicit_max_velocity_gets_past_the_limit_check(calibrated_file):
    import os
    master, slave = os.openpty()
    try:
        # 速度上限の確認を通れば、次の段階（応答しないサーボ）で止まる。ValueError（max_velocity）では止まらない。
        with pytest.raises(MissingServoError):
            _build(transport='serial', real_enable=True,
                   calibration_file=calibrated_file,
                   port=os.ttyname(slave), max_velocity_rad_s=1.0)
    finally:
        os.close(master)
        os.close(slave)


def test_mock_starts_without_an_explicit_max_velocity():
    n = _build(transport='mock')
    try:
        assert n.driver.max_velocity == 2.0
    finally:
        n.shutdown()
        n.destroy_node()


# R-06(f): 実機（serial）は、停止期限の根拠文書が無ければ起動しない。mock は対象外。
@pytest.fixture
def rationale_file(tmp_path):
    path = tmp_path / 'stop_deadline.md'
    path.write_text('# 停止期限の根拠\n')
    return str(path)


def test_real_refuses_to_start_without_a_stop_deadline_rationale(calibrated_file, tmp_path):
    missing = str(tmp_path / 'no_such_rationale.md')
    with pytest.raises(ValueError, match='stop_deadline'):
        _build(transport='serial', real_enable=True,
               calibration_file=calibrated_file, port='/dev/null',
               max_velocity_rad_s=1.0, stop_deadline_rationale_file=missing)


def test_real_refuses_an_empty_stop_deadline_rationale(calibrated_file, tmp_path):
    empty = tmp_path / 'empty_rationale.md'
    empty.write_text('')
    with pytest.raises(ValueError, match='stop_deadline'):
        _build(transport='serial', real_enable=True,
               calibration_file=calibrated_file, port='/dev/null',
               max_velocity_rad_s=1.0, stop_deadline_rationale_file=str(empty))


def test_real_exits_with_code_1_and_names_the_missing_rationale(calibrated_file, tmp_path):
    import subprocess
    import sys
    missing = str(tmp_path / 'no_such_rationale.md')
    r = subprocess.run(
        [sys.executable, '-m', 'so101_hardware.node', '--ros-args', '-p',
         'transport:=serial', '-p', 'real_enable:=true',
         '-p', f'calibration_file:={calibrated_file}', '-p', 'port:=/dev/null',
         '-p', 'max_velocity_rad_s:=1.0',
         '-p', f'stop_deadline_rationale_file:={missing}'],
        capture_output=True, text=True, timeout=60)
    assert r.returncode == 1, r.stderr
    assert 'stop_deadline' in r.stderr


def test_real_with_a_rationale_document_gets_past_the_rationale_check(
        calibrated_file, rationale_file):
    import os
    master, slave = os.openpty()
    try:
        # 根拠文書の確認を通れば、次の段階（応答しないサーボ）で止まる。ValueError（根拠文書）では止まらない。
        with pytest.raises(MissingServoError):
            _build(transport='serial', real_enable=True,
                   calibration_file=calibrated_file,
                   port=os.ttyname(slave), max_velocity_rad_s=1.0,
                   stop_deadline_rationale_file=rationale_file)
    finally:
        os.close(master)
        os.close(slave)


def test_real_finds_the_default_stop_deadline_rationale(calibrated_file):
    # パラメータで場所を指定しなければ、リポジトリの docs/so101/stop_deadline.md が標準の根拠文書になる。
    import os
    master, slave = os.openpty()
    try:
        with pytest.raises(MissingServoError):
            _build(transport='serial', real_enable=True,
                   calibration_file=calibrated_file,
                   port=os.ttyname(slave), max_velocity_rad_s=1.0)
    finally:
        os.close(master)
        os.close(slave)


def test_mock_starts_without_a_stop_deadline_rationale(tmp_path):
    n = _build(transport='mock',
               stop_deadline_rationale_file=str(tmp_path / 'no_such_rationale.md'))
    try:
        assert n.driver.max_velocity == 2.0
    finally:
        n.shutdown()
        n.destroy_node()


def test_node_raises_an_io_stall_when_the_whole_bus_disconnects():
    n = _build(transport='mock')
    try:
        for i in range(1, 7):
            n.driver.bus.transport.missing.add(i)   # 全台の切断を注入
        with pytest.raises(IoStallError):
            for _ in range(20):   # 周期 20 ms: 読みが止まって 2 周期を超えたら検出（100 ms の数値判定は driver 側の決定的な時計で担保）
                n._tick()
                time.sleep(0.03)
    finally:
        n.shutdown()
        n.destroy_node()
def test_node_turns_torque_off_when_the_whole_bus_disconnects():
    n = _build(transport='mock')
    try:
        n.driver.command(['gripper'], [0.3])
        for _ in range(20):
            n._tick()
            if all(n.driver.bus.transport.torque(i) == 1 for i in range(1, 7)):
                break
            time.sleep(0.03)
        assert all(n.driver.bus.transport.torque(i) == 1 for i in range(1, 7))
        sent_before = len(n.driver.bus.transport.sent)
        for i in range(1, 7):
            n.driver.bus.transport.missing.add(i)   # 全台の切断を注入
        with pytest.raises(IoStallError):
            for _ in range(20):   # 検出のついでにトルク OFF の指令が出る
                n._tick()
                time.sleep(0.03)
        # 切れたサーボは指令を受け取れない（レジスタは落ちたままにならない）ので、
        # 「指令が出る」はバスへ出たパケットで確かめる（R-06(d) の物差しは指令の送出）
        from so101_hardware import protocol
        offs = []
        for pkt in n.driver.bus.transport.sent[sent_before:]:
            _, inst, params = protocol.parse_instruction(pkt)
            if inst == protocol.INST_SYNC_WRITE and params[0] == protocol.REG_TORQUE_ENABLE:
                offs.append(params[2:])
        assert len(offs) == 1
        body = offs[0]
        assert [body[k] for k in range(0, len(body), 2)] == [1, 2, 3, 4, 5, 6]   # 全サーボ宛
        assert all(body[k] == 0 for k in range(1, len(body), 2))                 # 値は OFF
        assert not n.driver.torque_on
    finally:
        n.shutdown()
        n.destroy_node()


def test_sub_tick_limit_rejected_before_opening_bus(monkeypatch, calibrated_file):
    monkeypatch.setattr(node_mod, 'build_bus', lambda *args: pytest.fail('opened bus'))
    with pytest.raises(ValueError, match='less than 1 tick'):
        _build(transport='serial', real_enable=True, calibration_file=calibrated_file,
               max_velocity_rad_s=0.05)
