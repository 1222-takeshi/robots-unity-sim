"""ステージング済みの実演データを LeRobot 形式のデータセットへ変換する。

使い方（LeRobot 用の実行環境で実行する）:
  python -m so101_rl_env.write_lerobot \
      --staging ~/so101_il_datasets/pick_place_sim_v1_staging \
      --out ~/so101_il_datasets/pick_place_sim_v1

collect_demos.py が書いた中間形式（episodes.npz ＋
collection_summary.json）を読み、LeRobotDataset として保存する。
生成時の集計（collection_summary.json）はデータセットの
ディレクトリにも複写し、検証（verify_dataset.py）が
突き合わせに使えるようにする。

特徴の定義は 設計メモの設計どおり:
observation.state（関節状態6つ）、observation.object_state
（対象物の位置3つ＋色 one-hot 4つ）、action（関節目標6つ）、
刻みは 50 Hz。--include-images で固定俯瞰の RGB 動画を加える。
--max-episodes で先頭から書き出すエピソード数を制限できる。

タスク文は、エピソード記録に task があればそれを使い、なければ
対象色の同色の文（task_text）にする。zone_color が color と
異なるのに task の記録がないエピソードがあれば、保存先を作る前に
エラーで止める。

--include-relative-vector を付けた場合は、observation.object_state の
末尾に対象物位置 − 手先位置の 3 つを足して 10 次元にし、複写する
collection_summary.json に 'relative_vector': true を記録する。
"""

import argparse
from contextlib import ExitStack
import copy
import json
import os
import shutil

import numpy as np

from .act_common import RELATIVE_DIM, RELATIVE_NAMES
from .collect_demos import split_obs, task_text
from .render_episode import DEFAULT_SIZE, EpisodeRenderer, frames_from_raw_obs

FEATURES = {
    'observation.state': {
        'dtype': 'float32', 'shape': (6,),
        'names': ['shoulder_pan', 'shoulder_lift', 'elbow_flex',
                  'wrist_flex', 'wrist_roll', 'gripper']},
    'observation.object_state': {
        'dtype': 'float32', 'shape': (7,),
        'names': ['object_x', 'object_y', 'object_z',
                  'color_red', 'color_green', 'color_blue',
                  'color_yellow']},
    'action': {
        'dtype': 'float32', 'shape': (6,),
        'names': ['shoulder_pan', 'shoulder_lift', 'elbow_flex',
                  'wrist_flex', 'wrist_roll', 'gripper']},
}


IMAGE_KEY = 'observation.images.camera1'
IMAGE_FEATURE = {
    'dtype': 'video',
    'shape': (DEFAULT_SIZE, DEFAULT_SIZE, 3),
    'names': ['height', 'width', 'channels'],
}


def build_features(include_relative=False, include_images=False):
    """データセットの特徴定義を組み立てる（既定は FEATURES と同じ）。"""
    features = copy.deepcopy(FEATURES)
    if include_relative:
        obj = features['observation.object_state']
        obj['shape'] = (obj['shape'][0] + RELATIVE_DIM,)
        obj['names'] = obj['names'] + RELATIVE_NAMES
    if include_images:
        features[IMAGE_KEY] = copy.deepcopy(IMAGE_FEATURE)
    return features


def episode_task_text(episode, index):
    """エピソード記録からデータセットに書くタスク文を決める。"""
    text = episode.get('task')
    if text:
        return text
    color = episode['color']
    zone_color = episode.get('zone_color', color)
    if zone_color != color:
        raise SystemExit(
            f'エピソード {index} は指定置き場が対象色と異なります'
            f'（color={color}, zone_color={zone_color}）が、'
            'task の記録がありません')
    return task_text(color)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--staging', required=True)
    parser.add_argument('--out', required=True)
    parser.add_argument('--include-relative-vector', action='store_true',
                        help='対象物位置 − 手先位置を観測に加える')
    parser.add_argument('--include-images', action='store_true')
    parser.add_argument('--max-episodes', type=int, default=None)
    args = parser.parse_args(argv)
    if args.max_episodes is not None and args.max_episodes < 1:
        parser.error('--max-episodes must be positive')

    from lerobot.datasets.lerobot_dataset import LeRobotDataset

    with open(os.path.join(args.staging, 'collection_summary.json')) as f:
        sidecar = json.load(f)
    recorded = sidecar['episodes'][:args.max_episodes]
    texts = [episode_task_text(ep, i) for i, ep in enumerate(recorded)]

    if os.path.exists(args.out):
        raise SystemExit(f'保存先が既にあります: {args.out}')
    dataset = LeRobotDataset.create(
        repo_id='local/so101_pick_place_sim_v1', fps=50,
        features=build_features(args.include_relative_vector, args.include_images),
        root=args.out, robot_type='so101_sim', use_videos=args.include_images)
    sources = set()
    with ExitStack() as stack:
        arrays = stack.enter_context(np.load(os.path.join(args.staging, 'episodes.npz')))
        renderer = None
        for i, ep in enumerate(recorded):
            obs_seq = arrays[f'ep{i}_obs']
            act_seq = arrays[f'ep{i}_act']
            assert len(obs_seq) == ep['steps'] == len(act_seq)
            if args.include_images:
                image_key = f'ep{i}_img'
                if image_key in arrays:
                    images = arrays[image_key]
                    sources.add('staging')
                else:
                    if renderer is None:
                        renderer = stack.enter_context(EpisodeRenderer())
                    images = [renderer.render(frame) for frame in frames_from_raw_obs(obs_seq)]
                    sources.add('rendered')
                assert len(images) == ep['steps']
            text = texts[i]
            for t, (obs, action) in enumerate(zip(obs_seq, act_seq)):
                state, object_state = split_obs(
                    obs, include_relative=args.include_relative_vector)
                frame = {
                    'observation.state': state,
                    'observation.object_state': object_state,
                    'action': np.asarray(action, dtype=np.float32),
                    'task': text,
                }
                if args.include_images:
                    image = images[t]
                    assert image.shape == IMAGE_FEATURE['shape'] and image.dtype == np.uint8
                    frame[IMAGE_KEY] = image
                dataset.add_frame(frame)
            dataset.save_episode()
    if args.include_images:
        dataset.finalize()
        sidecar['images'] = {
            'feature': IMAGE_KEY,
            'dtype': IMAGE_FEATURE['dtype'],
            'shape': IMAGE_FEATURE['shape'],
            'camera': 'render_episode.DEFAULT_CAMERA (fixed overhead)',
            'source': next(iter(sources)) if len(sources) == 1 else 'mixed',
            'alignment': 'Image t corresponds to the recorded observation before action t.',
        }
    if args.include_relative_vector:
        sidecar['relative_vector'] = True
    if args.include_relative_vector or args.include_images or args.max_episodes is not None:
        sidecar['episodes'] = recorded
        with open(os.path.join(args.out, 'collection_summary.json'),
                  'w') as f:
            json.dump(sidecar, f, indent=2, ensure_ascii=False)
    else:
        shutil.copy(os.path.join(args.staging, 'collection_summary.json'),
                    os.path.join(args.out, 'collection_summary.json'))
    print(f'wrote LeRobot dataset to {args.out}: '
          f'episodes={len(recorded)} frames={dataset.num_frames}')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
