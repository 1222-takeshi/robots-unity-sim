"""実行時の依存がなくても画像評価入口を読み込めることを確認する。"""

import argparse
from pathlib import Path
import subprocess
import sys

import pytest

from so101_rl_env import eval_vla
from so101_rl_env.eval_provenance import PURPOSES


def test_import_does_not_load_runtime_dependencies():
    subprocess.run(
        [sys.executable, '-c', '''
import sys

for module in ('numpy', 'torch', 'lerobot', 'transformers', 'huggingface_hub',
               'mujoco', 'so101_rl_env.render_episode'):
    sys.modules[module] = None
from so101_rl_env import eval_vla
'''],
        cwd=Path(eval_vla.__file__).resolve().parents[1],
        check=True,
    )


def test_formal_purpose_is_selectable_but_requires_registration(tmp_path):
    out = tmp_path / 'out.json'
    with pytest.raises(SystemExit, match='formal_registration_missing'):
        eval_vla.main(['--checkpoint', 'c', '--tasks', 't', '--out', str(out),
                       '--purpose', 'formal'])
    assert not out.exists()


@pytest.mark.parametrize('purpose', PURPOSES)
def test_purpose_choices_cover_all_purposes(purpose, tmp_path):
    # タスクファイルが無いので引数解析の後で失敗する。解析での拒否（終了コード 2）ではないこと。
    with pytest.raises((SystemExit, OSError)) as info:
        eval_vla.main(['--checkpoint', 'c', '--tasks', str(tmp_path / 'none.json'),
                       '--out', str(tmp_path / 'o.json'), '--purpose', purpose])
    assert getattr(info.value, 'code', None) != 2


def test_unknown_purpose_is_rejected(tmp_path):
    with pytest.raises(SystemExit) as info:
        eval_vla.main(['--checkpoint', 'c', '--tasks', 't', '--out', 'o',
                       '--purpose', 'bogus'])
    assert info.value.code == 2


def test_camera_keys_only_include_dataset_view():
    features = {
        'observation.images.camera2': None,
        'observation.state': None,
        'observation.images.camera1': None,
        'observation.images_extra': None,
        'action': None,
    }
    assert eval_vla._camera_keys(features) == (
        'observation.images.camera1',
    )
    assert eval_vla._camera_keys({'observation.state': None}) == ()


@pytest.mark.parametrize('color', ('red', 'green', 'blue', 'yellow'))
def test_base_ja_matches_legacy_instruction(color):
    from so101_rl_env.collect_demos import task_text

    assert eval_vla._task_instruction({'color': color, 'zone_color': color}) == task_text(color)


def test_instruction_uses_requested_zone_language_and_template():
    assert eval_vla._task_instruction(
        {'color': 'red', 'zone_color': 'blue'}, 'train_p1', 'en',
    ) == 'Place the red block in the blue zone.'


def test_instruction_options_reject_evaluation_templates():
    parser = argparse.ArgumentParser()
    eval_vla._add_instruction_options(parser)
    with pytest.raises(SystemExit) as exc:
        parser.parse_args(['--template', 'eval_e1'])
    assert exc.value.code == 2


def test_rounded_list_is_four_digit_float_copy():
    import numpy as np
    source = np.array([0.123456, -1.0, 2.00004, 0.0, 3.14159265, 1e-6])
    rounded = eval_vla._rounded_list(source)
    assert rounded == [0.1235, -1.0, 2.0, 0.0, 3.1416, 0.0]
    assert all(type(v) is float for v in rounded)
    source[0] = 9.0
    assert rounded[0] == 0.1235


@pytest.mark.parametrize('gripper, distance, radius', (
    (0.1, 1.0, None),
    (0.0, 1.0, 0.03),
    (-0.1, 1.0, 0.03),
    (0.1, 0.02, 0.03),
    (0.1, 0.03, 0.03),
))
def test_close_gate_passes_action_through(gripper, distance, radius):
    np = pytest.importorskip('numpy')
    action = np.array([0.1, -0.2, 0.3, -0.4, 0.5, gripper])

    gated, suppressed = eval_vla.apply_close_gate(action, distance, radius)

    assert gated is action
    assert suppressed is False
    np.testing.assert_array_equal(action, [0.1, -0.2, 0.3, -0.4, 0.5, gripper])


def test_close_gate_zeroes_only_gripper_in_a_copy():
    np = pytest.importorskip('numpy')
    action = np.array([0.1, -0.2, 0.3, -0.4, 0.5, 0.1])

    gated, suppressed = eval_vla.apply_close_gate(action, 0.0301, 0.03)

    assert suppressed is True
    np.testing.assert_array_equal(gated, [0.1, -0.2, 0.3, -0.4, 0.5, 0.0])
    np.testing.assert_array_equal(action, [0.1, -0.2, 0.3, -0.4, 0.5, 0.1])


def test_placed_zone_distances_uses_task_zone_center_xy_for_designated_color():
    np = pytest.importorskip('numpy')
    from so101_rl_env.pickplace import ZONES

    custom_xy = (0.12, -0.05)
    task = {
        'color': 'red',
        'zone_color': 'blue',
        'block_pos': np.array([0.2, 0.0, 0.05]),
        '_resolved_object': {
            'start_center_m': [0.2, 0.0, 0.05],
            'start_rest_center_height_m': 0.05,
            'release_rest_center_height_m': 0.08,
            'zone_center_m': [custom_xy[0], custom_xy[1], 0.08],
            'start_surface_id': 'tray_start',
            'release_surface_id': 'tray_release',
        },
    }
    # z が異なっても水平距離のみで判定されること。
    placed = np.array([custom_xy[0] + 0.01, custom_xy[1], 0.99])
    distances = eval_vla._placed_zone_distances(placed, task)
    assert distances['blue'] == pytest.approx(0.01)
    assert min(distances, key=distances.__getitem__) == 'blue'
    for other in ('red', 'green', 'yellow'):
        expected = float(np.hypot(
            placed[0] - ZONES[other][0], placed[1] - ZONES[other][1]))
        assert distances[other] == pytest.approx(expected)


def test_placed_zone_distances_without_zone_color_uses_color_and_legacy_fallback():
    np = pytest.importorskip('numpy')
    from so101_rl_env.pickplace import ZONES

    placed = np.array([ZONES['green'][0], ZONES['green'][1], 0.50])
    legacy_task = {'color': 'green', 'block_pos': np.array([0.2, 0.0, 0.02])}
    distances = eval_vla._placed_zone_distances(placed, legacy_task)
    assert distances['green'] == pytest.approx(0.0)
    assert min(distances, key=distances.__getitem__) == 'green'
