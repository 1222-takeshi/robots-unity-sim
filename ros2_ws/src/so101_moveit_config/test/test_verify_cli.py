import sys
from pathlib import Path

import pytest

pytest.importorskip('rclpy')
pytest.importorskip('moveit_msgs.action')
pytest.importorskip('control_msgs.action')

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
import verify_moveit  # noqa: E402


@pytest.mark.parametrize('argv', [
    ['--stop-contract'],
    *[['--stop-contract', f'--result-wait-s={bound}'] for bound in ('0', '-1', 'inf', 'nan')],
    ['--result-wait-s=1'],
])
def test_requires_explicit_positive_finite_bound(argv):
    with pytest.raises(SystemExit) as exc:
        verify_moveit.parse_args(argv)
    assert exc.value.code == 2


def test_accepts_explicit_bound_and_preserves_ros_arguments():
    ros_args = ['--ros-args', '-r', '__node:=example']
    args, remaining = verify_moveit.parse_args(['--stop-contract', '--result-wait-s=1', *ros_args])
    assert args.result_wait_s == 1
    assert remaining == ros_args
    args, remaining = verify_moveit.parse_args(ros_args)
    assert args.result_wait_s is None
    assert remaining == ros_args
