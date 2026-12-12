"""bag の読み書きと replay の検査（rosbag2_py が要る）。"""
import pytest
import yaml

pytest.importorskip('rosbag2_py')

from geometry_msgs.msg import Twist

from sim2real_bringup import bag_io, replay
from sim2real_drivers.diffdrive import DiffDriveCore, MockWheelBus


def make_bag(path):
    msgs = []
    for k in range(30):
        m = Twist()
        m.linear.x = 0.2 + 0.01 * k
        msgs.append(('/cmd_vel', int(k * 1e8), m))
    bag_io.write_bag(str(path), {'/cmd_vel': 'geometry_msgs/msg/Twist'}, msgs)


def test_bag_metadata_and_missing_topics(tmp_path):
    make_bag(tmp_path / 'b')
    assert bag_io.bag_topics(str(tmp_path / 'b'))['/cmd_vel'] == ('geometry_msgs/msg/Twist', 30)
    assert bag_io.missing_topics(str(tmp_path / 'b'), ['/cmd_vel', '/odom']) == ['/odom']


def test_default_bag_is_mcap(tmp_path):
    make_bag(tmp_path / 'b')
    assert list((tmp_path / 'b').glob('*.mcap'))
    info = yaml.safe_load((tmp_path / 'b' / 'metadata.yaml').read_text())['rosbag2_bagfile_information']
    assert info['storage_identifier'] == 'mcap'


def test_harness_from_bag_is_bit_identical_three_times(tmp_path):
    make_bag(tmp_path / 'b')
    events = [(t / 1e9, ['linear_x', 'angular_z'], [m.linear.x, m.angular.z])
              for _, t, m in bag_io.read_messages(str(tmp_path / 'b'))]
    digests = set()
    for _ in range(3):
        clock = replay.SimClock()
        core = DiffDriveCore(MockWheelBus(0.1, 0.05, noise_std=0.01, seed=1), clock=clock)
        rows = replay.run_harness(lambda n, v: core.command(n, v), core.tick, clock, events, 0.02, 4.0)
        digests.add((len(rows), replay.digest(rows)))
    assert len(digests) == 1
