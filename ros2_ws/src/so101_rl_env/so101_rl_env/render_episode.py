"""Render recorded SO-101 observations with MuJoCo offscreen."""

import argparse
from copy import deepcopy
from dataclasses import asdict, dataclass
import json
import os
from pathlib import Path
from time import perf_counter
import xml.etree.ElementTree as ET

import numpy as np

from .act_common import (DATASET_OBJECT_KEY, GRIPPER_DIM, RELATIVE_NAMES,
                         STATE_KEY, derive_attached, policy_image_array)
from .env import JOINT_NAMES
from .kinematics import load_chain
from .object_definition_client import (DEFAULT_SURFACE_ID,
                                       ObjectDefinitionError, RenderContext,
                                       load_render_context)
from .pickplace import COLORS, PLACE_RADIUS_M, zone_center
from .urdf import URDF_FILENAME, default_urdf_path

DEFAULT_SIZE = 256


def _zone_centers(context):
    rest_z = context.rest_center_height_m[DEFAULT_SURFACE_ID]
    return {color: zone_center(color, rest_z) for color in COLORS}


def _scaled_half_extents(context):
    scale = context.center_to_render_origin['render_scale']
    return tuple(v * scale for v in context.render_box_half_extents_m)


def _render_pose(position, context):
    """幾何中心（環境では無回転）から描画原点の位置と MuJoCo クォータニオンを得る。"""
    transform = context.center_to_render_origin
    render_position = (np.asarray(position, dtype=float)
                       + np.asarray(transform['translation_m'], dtype=float))
    x, y, z, w = transform['rotation_xyzw']
    return render_position, np.array([w, x, y, z], dtype=float)


@dataclass(frozen=True)
class Camera:
    position: tuple = (0.53, -0.60, 0.64)
    target: tuple = (0.15, 0.0, 0.065)
    fovy: float = 42.0

    def axes(self):
        backward = np.subtract(self.position, self.target, dtype=float)
        right = np.cross([0, 0, 1], backward)
        if not np.isfinite(backward).all() or not np.linalg.norm(right):
            raise ValueError('Camera requires distinct positions and a nonvertical viewing direction')
        if not 0 < self.fovy < 180:
            raise ValueError('Camera fovy must be between 0 and 180 degrees')
        backward /= np.linalg.norm(backward)
        right /= np.linalg.norm(right)
        return right, np.cross(backward, right), backward


DEFAULT_CAMERA = Camera()


@dataclass(frozen=True)
class Frame:
    index: int
    timestamp: float
    joints: np.ndarray
    position: np.ndarray
    color: str
    relative: np.ndarray
    attached: bool

    @property
    def filename(self):
        return f'{self.index:06d}.png'


def frame_from_env(env, index):
    """PickPlaceEnv の現在状態から描画用 Frame を作る（eval_act と同じ構成）。"""
    position = env.object_pos.copy()
    return Frame(index=index, timestamp=index / 50.0, joints=env.q.copy(),
                 position=position, color=env.color,
                 relative=position - env.tcp(), attached=env.attached)


def render_policy_images(env, renderer, image_keys):
    """現在状態を描画し、方策入力の画像 dict（キー→(C,H,W) float32）を返す。"""
    rgb = renderer.render(frame_from_env(env, env.steps))
    image = policy_image_array(rgb)
    return {key: image for key in image_keys}


@dataclass(frozen=True)
class Episode:
    dataset: Path
    index: int
    fps: float
    frames: tuple[Frame, ...]


def frame_from_demo_record(index, joints, object_state, tcp, fps=50.0):
    """実演の記録列から描画用のフレームを組み立てる。"""
    joints = np.asarray(joints)
    object_state = np.asarray(object_state)
    tcp = np.asarray(tcp)
    if joints.shape != (6,) or object_state.shape != (7,) or tcp.shape != (3,):
        raise ValueError(
            '関節状態・対象物状態・手先位置の形は順に (6,), (7,), (3,) が必要です')

    position = object_state[:3]
    color = COLORS[int(np.argmax(object_state[3:7]))]
    relative = position - tcp
    # 付着はフレーム間の遷移で決まるため、単一フレームでは初期値になる。
    attached = bool(derive_attached(
        [joints[GRIPPER_DIM]], [np.linalg.norm(relative)])[0])
    return Frame(index, index / fps, joints.copy(), position.copy(), color,
                 relative, attached)


def frames_from_raw_obs(obs_seq, fps=50.0):
    """Restore render frames from the staging observations at each action."""
    obs = np.asarray(obs_seq)
    if obs.ndim != 2 or obs.shape[1] != 20:
        raise ValueError('Expected raw observations of shape (T, 20)')
    joints = obs[:, :6]
    position = obs[:, 9:12]
    relative = position - obs[:, 6:9]
    colors = obs[:, 12:16].argmax(axis=1)
    attached = derive_attached(joints[:, GRIPPER_DIM], np.linalg.norm(relative, axis=1))
    return tuple(
        Frame(i, i / fps, q, xyz, COLORS[color], vector, bool(held))
        for i, (q, xyz, color, vector, held) in enumerate(
            zip(joints, position, colors, relative, attached))
    )


def read_episode(dataset, episode_index):
    """Read one episode from a LeRobot v3 dataset with relative vectors."""
    import pyarrow.parquet as pq

    dataset = Path(dataset).expanduser().resolve()
    info = json.loads((dataset / 'meta/info.json').read_text())
    features = info['features']
    if tuple(features[STATE_KEY]['names']) != tuple(JOINT_NAMES):
        raise ValueError('Unexpected SO-101 joint order')
    object_names = features[DATASET_OBJECT_KEY]['names']
    expected = ['object_x', 'object_y', 'object_z',
                *(f'color_{color}' for color in COLORS), *RELATIVE_NAMES]
    if object_names[:len(expected)] != expected:
        raise ValueError('Expected object position, SO-101 color order and recorded relative vector')

    filters = [('episode_index', '=', episode_index)]
    metadata = pq.read_table(dataset / 'meta/episodes', filters=filters, columns=[
        'length', 'data/chunk_index', 'data/file_index', 'dataset_from_index',
        'dataset_to_index',
    ]).to_pylist()
    if len(metadata) != 1:
        raise ValueError(f'Expected one metadata row for episode {episode_index}, found {len(metadata)}')
    meta = metadata[0]
    shard = info['data_path'].format(chunk_index=meta['data/chunk_index'],
                                     file_index=meta['data/file_index'])
    table = pq.read_table(dataset / shard, filters=filters, columns=[
        'index', 'frame_index', 'timestamp', STATE_KEY, DATASET_OBJECT_KEY,
    ]).sort_by('frame_index')
    indices = table['frame_index'].to_pylist()
    if (not len(table) or len(table) != meta['length']
            or indices != list(range(len(table)))
            or table['index'].to_pylist() != list(range(
                meta['dataset_from_index'], meta['dataset_to_index']))):
        raise ValueError(f'Inconsistent frame indices for episode {episode_index}')

    stamps, joints, objects = (np.asarray(table[key].to_pylist(), dtype=float)
                               for key in ('timestamp', STATE_KEY, DATASET_OBJECT_KEY))
    if (joints.shape != (len(table), len(JOINT_NAMES))
            or objects.shape != (len(table), len(object_names))
            or not all(np.isfinite(a).all() for a in (stamps, joints, objects))):
        raise ValueError(f'Invalid observation data for episode {episode_index}')
    one_hot = objects[:, 3:3 + len(COLORS)]
    if not np.isin(one_hot, [0, 1]).all() or not (one_hot.sum(axis=1) == 1).all():
        raise ValueError(f'Invalid object color one-hot for episode {episode_index}')
    relative = objects[:, 3 + len(COLORS):len(expected)]
    attached = derive_attached(joints[:, GRIPPER_DIM], np.linalg.norm(relative, axis=1))
    frames = tuple(
        Frame(i, float(t), q, xyz, COLORS[color], vector, bool(held))
        for i, t, q, xyz, color, vector, held in zip(
            indices, stamps, joints, objects[:, :3], one_hot.argmax(axis=1), relative, attached)
    )
    return Episode(dataset, episode_index, float(info['fps']), frames)


def write_sidecar(episode, path, size=DEFAULT_SIZE, camera=DEFAULT_CAMERA,
                  object_definition=None):
    """Write episode metadata and PNG correspondence."""
    record = {
        'dataset': str(episode.dataset),
        'episode_index': episode.index,
        'fps': episode.fps,
        'resolution': [size, size],
        'camera': asdict(camera),
        'frames': [
            {'frame_index': f.index, 'timestamp': f.timestamp, 'filename': f.filename,
             'attached': f.attached, 'color': f.color}
            for f in episode.frames
        ],
    }
    if object_definition is not None:
        record['object_definition'] = deepcopy(
            object_definition.provenance['object_definition'])
        record['object_definition_repo_commit'] = object_definition.provenance[
            'object_definition_repo_commit']
    Path(path).write_text(json.dumps(record, indent=2) + '\n', encoding='utf-8')


def _urdf_path(description_path):
    if description_path is None:
        return Path(default_urdf_path()).resolve()
    path = Path(description_path).expanduser().resolve()
    return path if path.is_file() else path / 'urdf' / URDF_FILENAME


def fk_max_abs_error(episode, description_path=None):
    """Return the largest component error in object-minus-TCP, in meters."""
    chain = load_chain(_urdf_path(description_path))
    return max(float(np.max(np.abs(
        f.position - chain.fk(dict(zip(JOINT_NAMES, f.joints)))[0] - f.relative
    ))) for f in episode.frames)


def project_point(position, size=DEFAULT_SIZE, camera=DEFAULT_CAMERA):
    """Project a world point to pixel-center coordinates, with top-left origin."""
    x, y, z = np.asarray(camera.axes()) @ np.subtract(position, camera.position)
    if z >= 0:
        raise ValueError('Point is on or behind the camera plane')
    focal = size / (2 * np.tan(np.deg2rad(camera.fovy / 2)))
    return (size - 1) / 2 + focal * np.array([x, -y]) / -z


def _compile_scene(mujoco, urdf, size, camera, context):
    robot = ET.parse(urdf).getroot()
    compiler = robot.find('./mujoco/compiler')
    if compiler is None:
        extension = robot.find('mujoco')
        if extension is None:
            extension = ET.SubElement(robot, 'mujoco')
        compiler = ET.SubElement(extension, 'compiler')
    compiler.attrib.update(discardvisual='false', fusestatic='false', strippath='false')

    for link in robot.findall('link'):
        for collision in link.findall('collision'):
            link.remove(collision)
        for mesh in link.findall('./visual/geometry/mesh'):
            filename = mesh.attrib['filename']
            prefix = 'package://so101_description/'
            path = (urdf.parents[1] / filename.removeprefix(prefix)
                    if filename.startswith(prefix) else urdf.parent / filename)
            mesh.set('filename', str(path))

    spec = mujoco.MjSpec.from_string(ET.tostring(robot, encoding='unicode'))
    spec.visual.global_.offwidth = size
    spec.visual.global_.offheight = size
    world = spec.worldbody
    right, up, _ = camera.axes()
    world.add_camera(name='fixed', pos=camera.position, xyaxes=np.r_[right, up],
                     fovy=camera.fovy)
    world.add_light(pos=[.15, -.35, .9], dir=[0, .3, -1],
                    diffuse=[.7, .7, .7], castshadow=False)
    geom = mujoco.mjtGeom
    world.add_geom(name='floor', type=geom.mjGEOM_PLANE, size=[2, 2, .05],
                   rgba=[.30, .34, .39, 1], contype=0, conaffinity=0)
    for color, center in _zone_centers(context).items():
        world.add_geom(name=f'zone_{color}', type=geom.mjGEOM_CYLINDER,
                       pos=[*center[:2], .0005], size=[PLACE_RADIUS_M, .0005, 0],
                       rgba=[*(channel * .55 for channel in context.colors[color]), 1],
                       contype=0, conaffinity=0)
    block = world.add_body(name='block', mocap=True)
    block.add_geom(name='target', type=geom.mjGEOM_BOX,
                   size=_scaled_half_extents(context),
                   contype=0, conaffinity=0)
    return spec.compile()


class EpisodeRenderer:
    """Reusable offscreen scene. Use as a context manager to release EGL resources."""

    def __init__(self, size=DEFAULT_SIZE, camera=DEFAULT_CAMERA, description_path=None,
                 object_definition=None):
        if size <= 0:
            raise ValueError('Render size must be positive')
        context = load_render_context() if object_definition is None else object_definition
        if not isinstance(context, RenderContext):
            raise TypeError('object_definition には RenderContext を指定してください')
        self.object_definition = context
        os.environ.setdefault('MUJOCO_GL', 'egl')
        import mujoco

        self.size = size
        self.camera = camera
        self._mujoco = mujoco
        self._model = _compile_scene(mujoco, _urdf_path(description_path), size, camera,
                                     context)
        self._data = mujoco.MjData(self._model)
        self._addresses = [self._model.joint(name).qposadr.item() for name in JOINT_NAMES]
        self._target = self._model.geom('target')
        self._mocap = self._model.body('block').mocapid.item()
        self._renderer = mujoco.Renderer(self._model, width=size, height=size)

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self._renderer.close()

    def _update(self, frame):
        self._data.qpos[self._addresses] = frame.joints
        position, quaternion = _render_pose(frame.position, self.object_definition)
        self._data.mocap_pos[self._mocap] = position
        self._data.mocap_quat[self._mocap] = quaternion
        self._target.rgba[:] = (*self.object_definition.colors[frame.color], 1)
        self._mujoco.mj_kinematics(self._model, self._data)
        self._mujoco.mj_camlight(self._model, self._data)
        self._renderer.update_scene(self._data, camera='fixed')

    def scene_settings(self):
        """定義参照と実際にコンパイルされた描画設定を返す。"""
        context = self.object_definition
        return {
            'object_definition': deepcopy(context.provenance['object_definition']),
            'object_definition_repo_commit': context.provenance[
                'object_definition_repo_commit'],
            'colors': {color: list(context.colors[color]) for color in COLORS},
            'render_box_half_extents_m': list(context.render_box_half_extents_m),
            'center_to_render_origin': deepcopy(context.center_to_render_origin),
            'target_size_m': self._target.size.tolist(),
            'zone_centers_m': {
                color: center.tolist()
                for color, center in _zone_centers(context).items()},
            'zone_markers': {
                color: {
                    'pos': self._model.geom(f'zone_{color}').pos.tolist(),
                    'size': self._model.geom(f'zone_{color}').size.tolist(),
                    'rgba': self._model.geom(f'zone_{color}').rgba.tolist(),
                } for color in COLORS},
        }

    def render(self, frame):
        """Return an RGB array for one recorded frame."""
        self._update(frame)
        return self._renderer.render()

    def compare_projection(self, frame):
        """Compare the center projection with the visible geom-ID pixel centroid."""
        self._update(frame)
        self._renderer.enable_segmentation_rendering()
        try:
            ids = self._renderer.render()
        finally:
            self._renderer.disable_segmentation_rendering()
        y, x = np.where((ids[:, :, 0] == self._target.id)
                        & (ids[:, :, 1] == self._mujoco.mjtObj.mjOBJ_GEOM))
        uv = project_point(frame.position, self.size, self.camera)
        centroid = np.array([x.mean(), y.mean()]) if x.size else None
        return {
            'frame_index': frame.index,
            'projection_px': uv.tolist(),
            'visible_pixels': int(x.size),
            'centroid_px': centroid.tolist() if x.size else None,
            'error_px': float(np.linalg.norm(centroid - uv)) if x.size else None,
        }


def render_pngs(renderer, frames, out):
    """Save PNGs and return per-frame elapsed milliseconds including PNG writes."""
    from PIL import Image

    elapsed = []
    for frame in frames:
        start = perf_counter()
        Image.fromarray(renderer.render(frame)).save(Path(out) / frame.filename)
        elapsed.append((perf_counter() - start) * 1000)
    return elapsed


def write_mp4(episode, out, size):
    """Encode the saved PNG sequence at the dataset frame rate with OpenCV."""
    try:
        import cv2
    except ImportError as exc:
        raise RuntimeError('MP4 output requires OpenCV with MP4 encoding support') from exc
    if size % 2:
        raise ValueError('MP4 output requires an even image size with the OpenCV encoder')
    writer = cv2.VideoWriter(str(Path(out) / 'episode.mp4'),
                             cv2.VideoWriter_fourcc(*'mp4v'), episode.fps, (size, size))
    try:
        if not writer.isOpened():
            raise RuntimeError('OpenCV could not open the MP4 encoder (mp4v)')
        for frame in episode.frames:
            path = Path(out) / frame.filename
            image = cv2.imread(str(path))
            if image is None or image.shape[:2] != (size, size):
                raise RuntimeError(f'Cannot encode frame {path} at {size}x{size}')
            writer.write(image)
    finally:
        writer.release()


def render_episode(dataset, episode_index, out, *, size=DEFAULT_SIZE,
                   camera=DEFAULT_CAMERA, description_path=None, mp4=False):
    """Render a dataset episode and return its per-frame PNG timings in ms."""
    episode = read_episode(dataset, episode_index)
    out = Path(out).expanduser()
    out.mkdir(parents=True, exist_ok=True)
    with EpisodeRenderer(size, camera, description_path) as renderer:
        elapsed = render_pngs(renderer, episode.frames, out)
        context = renderer.object_definition
    write_sidecar(episode, out / 'sidecar.json', size, camera,
                  object_definition=context)
    if mp4:
        write_mp4(episode, out, size)
    return elapsed


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--dataset', required=True)
    parser.add_argument('--episode', required=True, type=int)
    parser.add_argument('--out', required=True)
    parser.add_argument('--size', type=int, default=DEFAULT_SIZE)
    parser.add_argument('--description-path', type=Path, help='Path to the so101_description package')
    parser.add_argument('--mp4', action='store_true')
    args = parser.parse_args(argv)
    try:
        render_episode(args.dataset, args.episode, args.out, size=args.size,
                       description_path=args.description_path, mp4=args.mp4)
    except (ImportError, ObjectDefinitionError, OSError, RuntimeError, ValueError) as exc:
        parser.exit(1, f'{parser.prog}: {exc}\n')


if __name__ == '__main__':
    main()
