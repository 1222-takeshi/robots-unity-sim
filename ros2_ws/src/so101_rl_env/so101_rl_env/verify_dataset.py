"""模倣学習データセットの検証: (a) 読み戻し確認 (b) 再生確認。

使い方:
  python -m so101_rl_env.verify_dataset \
      --dataset ~/so101_il_datasets/pick_place_sim_v1 --replay-count 5

  # 再生するエピソード番号を指定する場合
  python -m so101_rl_env.verify_dataset \\
      --dataset ~/so101_il_datasets/pick_place_sim_v5 \\
      --replay-indices 0,1250,1251

(a) LeRobot の読み込み機能でデータセットを読み戻し、エピソード数・
    各エピソードの長さ・観測と行動の形が、生成時の集計
    （collection_summary.json）と設計どおりかを確認する。
(b) 記録した行動列を数件分、ピック＆プレースのシミュへ再生し、
    実演時と同じ結果（成功し、置き位置もほぼ一致）になることを
    確認する。シミュは決定的なので、置き位置は厳密に一致するはず。
    引き継ぎ状態（handover）を持つ修正データのエピソードは、
    ホーム姿勢ではなくその状態を復元してから再生する。また
    close_start_frame を持つエピソードは、区間検出の閉指令開始が
    それと一致するかも記録する（合否の判定には使わない）。
    zone_color を持つエピソードは、その指定置き場で再生・判定する
    （持たないエピソードは対象色の置き場）。
"""

import argparse
from contextlib import ExitStack
from copy import deepcopy
import hashlib
import json
import os

import numpy as np

from .act_common import OBJECT_DIM, RELATIVE_DIM, RELATIVE_NAMES
from .object_definition_client import (ObjectDefinitionError,
                                       load_generation_context,
                                       resolve_generated_tasks)
from .render_episode import EpisodeRenderer, frame_from_env

_EPISODE_TASK_KEYS = (
    'block_pos',
    'color',
    'zone_color',
    'template_id',
    'type_id',
    'schema_version',
    'definition_version',
    'normalized_text_sha256',
    'start_surface_id',
    'release_surface_id',
    'start_rest_center_height_m',
    'release_rest_center_height_m',
    'zone_center_m',
)


def episode_task_row(ep):
    """保存エピソード記録から外部定義の解決対象となる生行を取り出す。"""
    if not isinstance(ep, dict):
        return ep
    return {key: deepcopy(ep[key]) for key in _EPISODE_TASK_KEYS if key in ep}


def _render_check_record(renderer, env):
    """再生中の現在状態を描画し、対応する観測と画像指紋を返す。"""
    frame = frame_from_env(env, env.steps)
    image = np.asarray(renderer.render(frame))
    if image.ndim != 3 or image.shape[2] != 3 or image.dtype != np.uint8:
        raise ValueError(f'描画画像の形または型が不正です: {image.shape} {image.dtype}')
    return {
        'steps': frame.index,
        'timestamp': frame.timestamp,
        'color': frame.color,
        'joints': frame.joints.tolist(),
        'object_pos': frame.position.tolist(),
        'relative': frame.relative.tolist(),
        'attached': frame.attached,
        'image_shape': list(image.shape),
        'image_sha256': hashlib.sha256(image.tobytes()).hexdigest(),
    }


def judge(env):
    """再生後の環境状態から成功判定（teacher の判定と同じ物差し）。"""
    from .pickplace import PLACE_RADIUS_M
    if not (env.released and env.lift_achieved):
        return False, None
    zone = env.target_zone()
    dist = float(np.hypot(env.object_pos[0] - zone[0],
                          env.object_pos[1] - zone[1]))
    return dist <= PLACE_RADIUS_M, dist


def parse_indices(text):
    """カンマ区切りのエピソード番号列を読む。"""
    return [int(v) for v in text.split(',') if v.strip()]


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--dataset', required=True)
    parser.add_argument('--replay-count', type=int, default=5)
    parser.add_argument('--replay-indices', type=parse_indices, default=None,
                        help='再生するエピソード番号（カンマ区切り）')
    parser.add_argument('--urdf', default=None)
    parser.add_argument('--render-check', action='store_true',
                        help='再生の開始・終了状態を外部定義の描画経路で描画する')
    args = parser.parse_args(argv)

    with open(os.path.join(args.dataset, 'collection_summary.json')) as f:
        sidecar = json.load(f)
    recorded = sidecar['episodes']

    # ---- (a) 読み戻し確認 ------------------------------------------------
    from lerobot.datasets.lerobot_dataset import LeRobotDataset

    dataset = LeRobotDataset(repo_id='local/so101_pick_place_sim_v1',
                             root=args.dataset)
    info = dataset.meta.info
    features = info['features']
    n_episodes = dataset.num_episodes
    n_frames = dataset.num_frames
    print(f'episodes={n_episodes} frames={n_frames} fps={info["fps"]}')
    print(f'features: ' + ', '.join(
        f'{k}{tuple(v["shape"])}' for k, v in features.items()
        if k in ('observation.state', 'observation.object_state',
                 'action')))

    hf = dataset.hf_dataset
    ep_col = np.asarray(hf['episode_index'])
    lengths = [int((ep_col == i).sum()) for i in range(n_episodes)]
    expected_lengths = [ep['steps'] for ep in recorded]
    # 相対ベクトル入りかどうかは特徴名の末尾で見分ける。
    object_feature = features['observation.object_state']
    object_names = list(object_feature.get('names') or [])
    object_dim = OBJECT_DIM
    if object_names[-RELATIVE_DIM:] == RELATIVE_NAMES:
        object_dim += RELATIVE_DIM
    a_checks = {
        'episode_count_matches': n_episodes == len(recorded),
        'frame_count_matches': n_frames == sum(expected_lengths),
        'per_episode_lengths_match': lengths == expected_lengths,
        'fps_is_50': info['fps'] == 50,
        'state_shape_6': tuple(features['observation.state']['shape'])
        == (6,),
        f'object_state_shape_{object_dim}': tuple(
            object_feature['shape']) == (object_dim,),
        'action_shape_6': tuple(features['action']['shape']) == (6,),
    }
    for k, v in a_checks.items():
        print(f'  (a) {k}: {v}')

    # ---- (b) 再生確認 ----------------------------------------------------
    from .act_common import GRIPPER_DIM, find_grasp_events
    from .collect_corrections import restore_env
    from .collect_recovery import restore_full_env
    from .pickplace import PickPlaceEnv, color_fields

    actions_col = np.asarray(hf['action'])
    replay_results = []
    if args.replay_indices is None:
        picks = list(range(min(args.replay_count, n_episodes)))
    else:
        picks = args.replay_indices
        bad = [i for i in picks if not 0 <= i < n_episodes]
        if bad or not picks:
            raise SystemExit(f'再生するエピソード番号が不正です: {bad}')
    ctx = load_generation_context()
    raw_rows = [episode_task_row(recorded[ep_idx]) for ep_idx in picks]
    resolved_tasks = resolve_generated_tasks(raw_rows, ctx)
    states_col = np.asarray(hf['observation.state'])
    render_stack = ExitStack()
    renderer = None
    render_episodes = []
    if args.render_check:
        renderer = render_stack.enter_context(EpisodeRenderer())
        if renderer.object_definition.provenance != ctx.provenance:
            render_stack.close()
            raise ObjectDefinitionError(
                '再生と描画で対象定義の来歴が一致しません')
    for ep_idx, task in zip(picks, resolved_tasks):
        ep = recorded[ep_idx]
        mask = ep_col == ep_idx
        actions = actions_col[mask]
        env = PickPlaceEnv(args.urdf)
        handover = ep.get('handover')
        if handover is None:
            env.reset(task)
        elif 'grasp_offset' in handover:
            # 掴み成立直後からの引き継ぎ（掴んだ状態ごと復元する）
            restore_full_env(env, task, {
                'q': handover['q'],
                'object_pos': handover['object_pos'],
                'steps': handover['env_step'],
                'attached': True,
                'grasp_offset': handover['grasp_offset'],
                'lift_streak': 0,
                'lift_achieved': False,
                'released': False})
        else:
            restore_env(env, task, {'q': handover['q'],
                                    'object_pos': handover['object_pos'],
                                    'steps': handover['env_step']})
        rendered = None
        if renderer is not None:
            rendered = {'episode': ep_idx,
                        'initial': _render_check_record(renderer, env)}
        for a in actions:
            env.step(np.asarray(a, dtype=float))
        if rendered is not None:
            rendered['final'] = _render_check_record(renderer, env)
            render_episodes.append(rendered)
        ok, dist = judge(env)
        pos_err = float(np.linalg.norm(
            env.object_pos - np.array(ep['object_pos'], dtype=float)))
        close_match = None
        if 'close_start_frame' in ep:
            close_start, _, _ = find_grasp_events(
                actions[:, GRIPPER_DIM], states_col[mask][:, GRIPPER_DIM])
            close_match = close_start == ep['close_start_frame']
        replayed = {
            'episode': ep_idx, **color_fields(ep), 'steps': env.steps,
            'success': bool(ok), 'placed_distance_m': dist,
            'final_object_pos_error_m': pos_err,
            'segment_close_start_match': close_match}
        if handover is not None:
            replayed['replay_from_handover'] = True
        replay_results.append(replayed)
        colors = '->'.join(color_fields(ep).values())
        print(f'  (b) ep{ep_idx} ({colors}): success={ok} '
              f'steps={env.steps} placed_dist={dist} pos_err={pos_err:.2e} '
              f'close_start_match={close_match}')

    render_settings = renderer.scene_settings() if renderer is not None else None
    render_stack.close()
    result = {'readback': a_checks,
              'episode_lengths_first5': lengths[:5],
              'replay': replay_results,
              'replay_all_success': all(r['success']
                                        for r in replay_results),
              'object_definition': deepcopy(
                  ctx.provenance['object_definition']),
              'object_definition_repo_commit': ctx.provenance[
                  'object_definition_repo_commit']}
    if render_settings is not None:
        result['render_check'] = {
            'scene_settings': render_settings,
            'episodes': render_episodes,
        }
    print(json.dumps(result, indent=2, ensure_ascii=False))
    with open(os.path.join(args.dataset, 'verification.json'), 'w') as f:
        json.dump(result, f, indent=2, ensure_ascii=False)
    ok_all = all(a_checks.values()) and result['replay_all_success']
    print('VERIFY', 'PASS' if ok_all else 'FAIL')
    return 0 if ok_all else 1


if __name__ == '__main__':
    raise SystemExit(main())
