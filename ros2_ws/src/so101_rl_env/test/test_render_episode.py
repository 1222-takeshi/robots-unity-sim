import json
import os
from pathlib import Path
import subprocess
import sys

import numpy as np
import pytest

from so101_rl_env.act_common import DATASET_OBJECT_KEY, RELATIVE_NAMES, STATE_KEY
from so101_rl_env.env import JOINT_NAMES
from so101_rl_env.object_definition_client import RenderContext
from so101_rl_env.pickplace import COLORS, ZONES
from so101_rl_env import render_episode as render_module
from so101_rl_env.render_episode import (
    Camera, EpisodeRenderer, frame_from_env, project_point,
    read_episode, render_pngs, render_policy_images, write_sidecar,
)


def _context(**overrides):
    values = {
        'repo_root': Path('/tmp/repo'),
        'colors': {
            'red': (.91, .12, .10), 'green': (.15, .73, .21),
            'blue': (.08, .39, .98), 'yellow': (.97, .78, .12)},
        'render_box_half_extents_m': (.02, .02, .02),
        'center_to_render_origin': {
            'translation_m': [0.0, 0.0, 0.0],
            'rotation_xyzw': [0.0, 0.0, 0.0, 1.0],
            'render_scale': 1.0},
        'rest_center_height_m': {'reference_desk': .02},
        'legacy_reference': {'type_id': 'block_cube_40'},
        'provenance': {
            'object_definition': {
                'type_id': 'block_cube_40', 'schema_version': 1,
                'definition_version': 1,
                'normalized_text_sha256': 'a' * 64,
                'repository': '1222-takeshi/robots-unity-sim-public',
                'index_path': 'object_definitions/index.yaml'},
            'object_definition_repo_commit': 'b' * 40},
    }
    values.update(overrides)
    return RenderContext(**values)


class StubEnv:
    def __init__(self):
        self.object_pos = np.array([0.25, 0.125, 0.0625])
        self.q = np.arange(6, dtype=float)
        self.color = 'green'
        self.attached = True
        self.steps = 23

    def tcp(self):
        return np.array([0.125, 0.25, 0.0625])


def test_frame_from_env():
    env = StubEnv()
    frame = frame_from_env(env, env.steps)

    assert frame.index == env.steps
    assert frame.timestamp == env.steps / 50
    np.testing.assert_array_equal(frame.joints, env.q)
    np.testing.assert_array_equal(frame.position, env.object_pos)
    assert frame.color == env.color
    np.testing.assert_array_equal(frame.relative, [0.125, -0.125, 0.0])
    assert frame.attached is True

    env.q[:] = 0
    env.object_pos[:] = 0
    np.testing.assert_array_equal(frame.joints, np.arange(6))
    np.testing.assert_array_equal(frame.position, [0.25, 0.125, 0.0625])


def test_render_policy_images():
    class FakeRenderer:
        def __init__(self):
            self.frames = []

        def render(self, frame):
            self.frames.append(frame)
            return np.array([[[0, 128, 255], [255, 0, 128]],
                             [[128, 255, 0], [0, 255, 128]]], dtype=np.uint8)

    env = StubEnv()
    renderer = FakeRenderer()
    keys = ['observation.images.camera1', 'observation.images.camera2']
    images = render_policy_images(env, renderer, keys)

    assert [frame.index for frame in renderer.frames] == [env.steps]
    assert set(images) == set(keys)
    image = images[keys[0]]
    assert images[keys[1]] is image
    assert image.shape == (3, 2, 2)
    assert image.dtype == np.float32
    assert image.min() == 0.0
    assert image.max() == 1.0
    np.testing.assert_allclose(
        image, np.array([[[0, 255], [128, 0]],
                         [[128, 0], [255, 255]],
                         [[255, 128], [0, 128]]]) / 255)


@pytest.fixture
def recorded_episode(tmp_path):
    pa = pytest.importorskip('pyarrow')
    pq = pytest.importorskip('pyarrow.parquet')
    info = {
        'fps': 50,
        'data_path': 'data/chunk-{chunk_index:03d}/file-{file_index:03d}.parquet',
        'features': {
            STATE_KEY: {'names': JOINT_NAMES},
            DATASET_OBJECT_KEY: {'names': [
                'object_x', 'object_y', 'object_z',
                *(f'color_{color}' for color in COLORS), *RELATIVE_NAMES,
            ]},
        },
    }
    meta = tmp_path / 'meta/episodes/chunk-001/file-002.parquet'
    meta.parent.mkdir(parents=True)
    (tmp_path / 'meta/info.json').write_text(json.dumps(info))
    pq.write_table(pa.table({
        'episode_index': [6, 7], 'length': [1, 4],
        'data/chunk_index': [2, 2], 'data/file_index': [3, 3],
        'dataset_from_index': [99, 100], 'dataset_to_index': [100, 104],
    }), meta)

    shard = tmp_path / info['data_path'].format(chunk_index=2, file_index=3)
    shard.parent.mkdir(parents=True)
    objects = [[.24, .15, .02, *color, .01, 0, 0] for color in np.eye(4).tolist()]
    table = pa.table({
        'episode_index': [6, 7, 7, 7, 7],
        'index': list(range(99, 104)),
        'frame_index': [0, 0, 1, 2, 3],
        'timestamp': [0, 0, .02, .04, .06],
        STATE_KEY: [[0.] * 5 + [gripper] for gripper in [0., .1, .85, .5, .1]],
        DATASET_OBJECT_KEY: [objects[0], *objects],
    })
    pq.write_table(table.take([3, 0, 4, 1, 2]), shard)
    return read_episode(tmp_path, 7)


def test_restore_frames_and_sidecar(recorded_episode, tmp_path):
    frames = recorded_episode.frames
    assert [f.index for f in frames] == [0, 1, 2, 3]
    assert [f.timestamp for f in frames] == [0, .02, .04, .06]
    assert [f.attached for f in frames] == [False, True, True, False]
    assert tuple(f.color for f in frames) == COLORS
    np.testing.assert_array_equal(frames[1].joints, [0, 0, 0, 0, 0, .85])
    np.testing.assert_array_equal(frames[1].position, [.24, .15, .02])
    np.testing.assert_array_equal(frames[1].relative, [.01, 0, 0])

    camera = Camera(position=(0, -2, 0), target=(0, 0, 0), fovy=90)
    path = tmp_path / 'sidecar.json'
    write_sidecar(recorded_episode, path, size=80, camera=camera,
                  object_definition=_context())
    record = json.loads(path.read_text())
    assert record['dataset'] == str(tmp_path)
    assert record['episode_index'] == 7
    assert record['fps'] == 50
    assert record['resolution'] == [80, 80]
    assert record['camera'] == {'position': [0, -2, 0], 'target': [0, 0, 0], 'fovy': 90}
    assert record['object_definition']['normalized_text_sha256'] == 'a' * 64
    assert record['object_definition_repo_commit'] == 'b' * 40
    assert record['frames'][1] == {
        'frame_index': 1, 'timestamp': .02, 'filename': '000001.png',
        'attached': True, 'color': 'green',
    }


def test_project_point():
    camera = Camera(position=(0, -2, 0), target=(0, 0, 0), fovy=90)
    np.testing.assert_allclose(project_point((0, 0, 0), 100, camera), [49.5, 49.5])
    np.testing.assert_allclose(project_point((1, 0, 1), 100, camera), [74.5, 24.5])
    with pytest.raises(ValueError, match='behind'):
        project_point((0, -3, 0), 100, camera)


def test_import_without_mujoco():
    subprocess.run([sys.executable, '-c', '''
import sys
sys.modules["mujoco"] = None
from so101_rl_env import render_episode
'''], check=True)


def test_render_png_and_projection(recorded_episode, tmp_path):
    os.environ.setdefault('MUJOCO_GL', 'egl')
    try:
        import mujoco  # noqa: F401
    except ImportError as exc:
        pytest.skip(str(exc))
    image = pytest.importorskip('PIL.Image')
    frames = recorded_episode.frames[:2]
    with EpisodeRenderer(size=128) as renderer:
        timings = render_pngs(renderer, frames, tmp_path)
        projection = renderer.compare_projection(frames[-1])
        settings = renderer.scene_settings()
    assert settings['colors']['blue'] == [.08, .39, .98]
    assert settings['render_box_half_extents_m'] == [.02, .02, .02]
    assert settings['target_size_m'] == [.02, .02, .02]
    assert settings['center_to_render_origin']['rotation_xyzw'] == [0.0, 0.0, 0.0, 1.0]
    assert settings['zone_markers']['red']['pos'][2] == .0005

    assert len(timings) == len(frames)
    assert all(t > 0 for t in timings)
    for frame in frames:
        with image.open(tmp_path / frame.filename) as png:
            assert (png.format, png.mode, png.size) == ('PNG', 'RGB', (128, 128))
    assert projection['visible_pixels'] > 0
    assert projection['error_px'] < 2


def test_resolved_render_values_and_identity_pose():
    context = _context()
    assert render_module._scaled_half_extents(context) == (.02, .02, .02)
    for color in COLORS:
        np.testing.assert_array_equal(
            render_module._zone_centers(context)[color], ZONES[color])
    position, quaternion = render_module._render_pose([.24, .15, .02], context)
    np.testing.assert_array_equal(position, [.24, .15, .02])
    np.testing.assert_array_equal(quaternion, [1.0, 0.0, 0.0, 0.0])
    assert not hasattr(render_module, 'PALETTE')


def test_center_to_render_origin_is_applied():
    context = _context(
        render_box_half_extents_m=(.01, .02, .03),
        center_to_render_origin={
            'translation_m': [.01, -.02, .03],
            'rotation_xyzw': [0.0, 0.0, 1.0, 0.0],
            'render_scale': 2.0},
        rest_center_height_m={'reference_desk': .05})
    position, quaternion = render_module._render_pose([.24, .15, .05], context)
    np.testing.assert_allclose(position, [.25, .13, .08])
    np.testing.assert_array_equal(quaternion, [0.0, 0.0, 0.0, 1.0])
    assert render_module._scaled_half_extents(context) == (.02, .04, .06)
    assert render_module._zone_centers(context)['red'][2] == .05


def test_renderer_rejects_unresolved_context():
    with pytest.raises(TypeError, match='RenderContext'):
        EpisodeRenderer(object_definition={'colors': {}})
