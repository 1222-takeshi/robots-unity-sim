"""R-08 (a): SO-101 の driver（ArmDriver + レジスタ再現 mock）を固定刻みの harness で 3 回回して、全要素がビット一致。

入力は bag（/joint_commands）から読んだ指令の列。DDS も実時間も使わない。
"""
import pytest

from helpers import IDS, FakeClock, template_joints
from so101_hardware.driver import ArmDriver
from so101_hardware.mock import MockTransport
from so101_hardware.sts3215 import STS3215Bus

pytest.importorskip('rosbag2_py')
from sim2real_bringup import bag_io, replay    # noqa: E402

NAMES = ['shoulder_pan', 'shoulder_lift', 'elbow_flex', 'wrist_flex', 'wrist_roll', 'gripper']


def make_bag(path):
    from sensor_msgs.msg import JointState
    msgs = []
    for k in range(60):
        m = JointState(name=NAMES, position=[0.1 * ((k + i) % 5) - 0.2 for i in range(6)])
        msgs.append(('/joint_commands', int(k * 1e8), m))
    bag_io.write_bag(str(path), {'/joint_commands': 'sensor_msgs/msg/JointState'}, msgs)


def one_run(events, noise):
    clk = FakeClock()
    mock = MockTransport(ids=IDS, clock=clk, sleep=clk.sleep, tau_s=0.05, noise_ticks=noise, seed=11)
    joints, _ = template_joints()
    d = ArmDriver(STS3215Bus(mock, clock=clk), joints, clock=clk, nominal_dt_s=0.02)
    d.start()
    sim = replay.SimClock()

    def command(names, values):
        d.command(names, values)

    def tick(t):
        clk.t = 100.0 + t
        state = d.step()
        return {f'{n}.{k}': v for n, (p, vel) in state.items() for k, v in (('pos', p), ('vel', vel))}
    rows = replay.run_harness(command, tick, sim, events, 0.02, 6.0)
    d.shutdown()
    return rows


@pytest.mark.parametrize('noise', [0.0, 1.5])
def test_r08a_three_runs_bit_identical(tmp_path, noise):
    make_bag(tmp_path / 'b')
    events = [(t / 1e9, list(m.name), list(m.position)) for _, t, m in bag_io.read_messages(str(tmp_path / 'b'))]
    runs = [one_run(events, noise) for _ in range(3)]
    assert len(runs[0]) > 100 and len({len(r) for r in runs}) == 1
    assert runs[0] == runs[1] == runs[2]
    assert len({replay.digest(r) for r in runs}) == 1
