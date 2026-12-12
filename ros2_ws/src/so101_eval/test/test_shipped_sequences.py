"""同梱のシーケンス（so101_joint_commander/config/targets_*.yaml）が、評価で判定できる長さを持つことを確かめる。"""
import glob
import os

import pytest
import yaml

from so101_eval import metrics
from so101_joint_commander import joints

HERE = os.path.dirname(os.path.abspath(__file__))


def _config_dirs():
    dirs = [os.path.join(HERE, '..', '..', 'so101_joint_commander', 'config')]   # ソースツリー
    try:
        from ament_index_python.packages import get_package_share_directory
        dirs.append(os.path.join(get_package_share_directory('so101_joint_commander'), 'config'))
    except Exception:
        pass
    return [d for d in dirs if glob.glob(os.path.join(d, 'targets_*.yaml'))]


FILES = sorted({os.path.basename(f) for d in _config_dirs() for f in glob.glob(os.path.join(d, 'targets_*.yaml'))})


def _load(name):
    for d in _config_dirs():
        path = os.path.join(d, name)
        if os.path.exists(path):
            with open(path) as f:
                return joints.load_sequence(yaml.safe_load(f))
    raise AssertionError(name)


def test_all_five_shipped_sequences_are_found():
    assert FILES == ['targets_hold.yaml', 'targets_limits.yaml', 'targets_names.yaml',
                     'targets_poses.yaml', 'targets_steps.yaml']


@pytest.mark.parametrize('name', FILES)
def test_every_step_leaves_a_judging_window(name):
    c = metrics.DEFAULT_CRITERIA
    steps = _load(name)
    for s in steps:
        window = s['hold_s'] - c['settle_after_s']
        assert window >= c['min_window_s'], f"{name} step '{s['name']}': hold_s {s['hold_s']} leaves {window:.2f} s"
        # 50 Hz で、判定区間に十分なサンプルが入る（受信が最低限の 80% でも 10 個以上）
        assert window * c['expected_rate_hz'] * c['coverage_min_fraction'] >= 10
    assert metrics.validate_sequence_windows(steps) == []
