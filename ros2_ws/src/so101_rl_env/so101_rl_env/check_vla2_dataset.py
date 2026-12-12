"""指定置き場つきデータセットの検証（登録した条件2〜4と件数の照合）。

使い方（LeRobot 用の実行環境で実行する）:
  MUJOCO_GL=egl python -m so101_rl_env.check_vla2_dataset \
      --dataset ~/so101_il_datasets/pick_place_sim_vla2_img \
      --staging ~/so101_il_datasets/pick_place_sim_vla2_staging \
      --out vla2_check.json

条件1（形式の検証と再生確認）は verify_dataset で別に行う。

- 条件2: 各組み合わせの先頭エピソードの先頭・中央・末尾で、デコード
  画像とステージングの観測から描画した画像の平均絶対差（0〜255）が
  範囲内であること。非画像の列は全フレームでステージング由来の値と
  一致すること。
- 条件3: 件数と分離。文はテンプレート ID の記録だけでなく文字列
  そのもので照合する。
- 条件4: 指定置き場とタスク文の記録。

件数の期待値は --per-combo（既定は登録値の 50）から決まる。小規模な
確認で変えた値は結果の JSON の expected に残る。
全項目が通れば終了コード 0、それ以外は 1。
"""

import argparse
from collections import Counter
import json
from pathlib import Path

import numpy as np

from .act_common import DATASET_OBJECT_KEY, STATE_KEY
from .collect_demos import split_obs
from .collect_vla2 import (COMBINATIONS, DEFAULT_PER_COMBO,
                           HELD_OUT_COMBINATIONS, LANGUAGE, combo_name,
                           template_id_for)
from .pickplace import COLORS, ZONES
from .task_templates import (EVAL_TEMPLATE_IDS, TEMPLATE_IDS,
                             TRAIN_TEMPLATE_IDS, instruction_text)

# VLA-1 の画像照合と同じ範囲（0〜255 の平均絶対差）。
MAE_MIN, MAE_MAX = 1.19, 3.28
RECORD_KEYS = ('color', 'zone_color', 'task', 'template_id')
ACTION_KEY = 'action'


def sentence_table():
    """16 通り×全テンプレートの文 → (color, zone_color, template_id)。"""
    return {
        instruction_text({'color': c, 'zone_color': z}, t, LANGUAGE): (c, z, t)
        for c in COLORS for z in COLORS for t in TEMPLATE_IDS}


def expected_sentences(per_combo):
    """割り当て規則で現れるはずの文（per_combo が 4 以上なら 48 文）。"""
    return {
        instruction_text({'color': color, 'zone_color': zone},
                         template_id_for(c, k), LANGUAGE)
        for c, (color, zone) in enumerate(COMBINATIONS)
        for k in range(min(per_combo, len(TRAIN_TEMPLATE_IDS)))}


def _item(actual, expected, passed=None):
    return {'pass': bool(actual == expected if passed is None else passed),
            'expected': expected, 'actual': actual}


def _section(items):
    return {'pass': all(v['pass'] for v in items.values()), 'items': items}


def episode_sentences(data):
    """全フレームの task_index が指す文を、エピソードごとの集合にする。"""
    sentences = {}
    pairs = zip(data['episode_index'].tolist(), data['task_index'].tolist())
    for episode, task_index in sorted(set(pairs)):
        sentences.setdefault(episode, set()).add(
            data['tasks'].get(task_index))
    return sentences


def check_counts(records, data, per_combo):
    """条件3: 件数と分離。

    data は tasks（task_index → 文）、meta_tasks（エピソードごとの
    meta/episodes の文の列）、episode_index・task_index（全フレーム）。
    """
    total = per_combo * len(COMBINATIONS)
    per_template = total // len(TRAIN_TEMPLATE_IDS)
    table = sentence_table()
    names = [combo_name(c) for c in COMBINATIONS]
    held = [combo_name(c) for c in HELD_OUT_COMBINATIONS]

    record_combos = Counter(
        combo_name((r.get('color'), r.get('zone_color'))) for r in records)
    sentences = episode_sentences(data)
    # 1 エピソードに 1 文のものだけを件数に数える。
    parsed = [table.get(next(iter(s))) for s in sentences.values()
              if len(s) == 1]
    parsed = [p for p in parsed if p is not None]
    sentence_combos = Counter(combo_name(p[:2]) for p in parsed)
    sentence_templates = Counter(p[2] for p in parsed)

    eval_texts = {s for s, (_, _, t) in table.items()
                  if t in EVAL_TEMPLATE_IDS}
    in_tasks = sum(s in eval_texts for s in data['tasks'].values())
    in_meta = sum(s in eval_texts for row in data['meta_tasks'] for s in row)
    expected_set = expected_sentences(per_combo)
    actual_set = set(data['tasks'].values())
    expected_combos = {n: per_combo for n in names}
    expected_templates = {t: per_template for t in TRAIN_TEMPLATE_IDS}

    return _section({
        'episodes_in_staging': _item(len(records), total),
        'episodes_in_dataset': _item(len(data['meta_tasks']), total),
        'episodes_with_frames': _item(len(sentences), total),
        'per_combo_from_records': _item(dict(record_combos), expected_combos),
        'per_combo_from_sentences': _item(dict(sentence_combos),
                                          expected_combos),
        'held_out_in_records': _item(
            sum(record_combos[n] for n in held), 0),
        'held_out_in_sentences': _item(
            sum(table[s][:2] in HELD_OUT_COMBINATIONS
                for s in actual_set if s in table), 0),
        'per_template_from_sentences': _item(dict(sentence_templates),
                                             expected_templates),
        'per_template_from_records': _item(
            dict(Counter(r.get('template_id') for r in records)),
            expected_templates),
        'eval_sentences_in_tasks_parquet': _item(in_tasks, 0),
        'eval_sentences_in_meta_episodes': _item(in_meta, 0),
        'tasks_parquet_sentence_set': _item(
            {'count': len(actual_set),
             'missing': sorted(expected_set - actual_set),
             'unexpected': sorted(map(str, actual_set - expected_set))},
            {'count': len(expected_set), 'missing': [], 'unexpected': []}),
    })


def check_records(records, staging_obs, data):
    """条件4: 指定置き場とタスク文の記録。

    staging_obs(i) はエピソード i の観測 (T, 20) を返す（無ければ None）。
    actual は不一致のエピソード番号の列。
    """
    bad = {name: [] for name in (
        'record_keys_present', 'task_matches_template',
        'dataset_task_index_matches', 'staging_zone_position_matches',
        'staging_color_onehot_matches')}
    sentences = episode_sentences(data)
    for i, record in enumerate(records):
        if any(not record.get(k) for k in RECORD_KEYS):
            for name in bad:
                bad[name].append(i)
            continue
        color, zone = record['color'], record['zone_color']
        known = (color in COLORS and zone in COLORS
                 and record['template_id'] in TEMPLATE_IDS)
        if not known or record['task'] != instruction_text(
                record, record['template_id'], LANGUAGE):
            bad['task_matches_template'].append(i)
        if sentences.get(i) != {record['task']}:
            bad['dataset_task_index_matches'].append(i)
        obs = staging_obs(i)
        if (obs is None or zone not in COLORS
                or not (obs[:, 16:19] == ZONES[zone].astype(obs.dtype)).all()):
            bad['staging_zone_position_matches'].append(i)
        onehot = np.array([c == color for c in COLORS], dtype=float)
        if obs is None or not (obs[:, 12:16] == onehot).all():
            bad['staging_color_onehot_matches'].append(i)
    extra = sorted(set(sentences) - set(range(len(records))))
    bad['dataset_task_index_matches'] += extra
    items = {name: _item(v, []) for name, v in bad.items()}
    items['episodes_checked'] = _item(len(records), len(records),
                                      passed=bool(records))
    return _section(items)


def check_columns(records, staging, data):
    """条件2の追加確認: 非画像の列が全フレームでステージングと一致する。

    staging は ep{i}_obs・ep{i}_act を持つ対応表。
    """
    mismatched = {key: [] for key in (
        'frame_count', STATE_KEY, ACTION_KEY, DATASET_OBJECT_KEY)}
    frames = 0
    for i in range(len(records)):
        rows = np.flatnonzero(data['episode_index'] == i)
        rows = rows[np.argsort(data['frame_index'][rows], kind='stable')]
        if f'ep{i}_obs' not in staging or f'ep{i}_act' not in staging:
            mismatched['frame_count'].append(i)
            continue
        obs, act = staging[f'ep{i}_obs'], staging[f'ep{i}_act']
        if (not len(obs) == len(act) == len(rows) > 0 or not np.array_equal(
                data['frame_index'][rows], np.arange(len(rows)))):
            mismatched['frame_count'].append(i)
            continue
        split = [split_obs(o, include_relative=True) for o in obs]
        expected = {
            STATE_KEY: np.stack([s for s, _ in split]),
            DATASET_OBJECT_KEY: np.stack([o for _, o in split]),
            ACTION_KEY: np.asarray(act, dtype=np.float32),
        }
        for key, value in expected.items():
            if not np.array_equal(data[key][rows], value):
                mismatched[key].append(i)
        frames += len(rows)
    items = {f'mismatched_episodes:{k}': _item(v, [])
             for k, v in mismatched.items()}
    total = len(data['episode_index'])
    items['frames_compared'] = _item(frames, total, passed=frames == total > 0)
    return _section(items)


def first_episode_per_combo(records):
    picks = {}
    for i, record in enumerate(records):
        picks.setdefault((record.get('color'), record.get('zone_color')), i)
    return {combo_name(c): picks[c] for c in COMBINATIONS if c in picks}


def check_images(records, staging, data, decode, render):
    """条件2: 抜き取ったフレームの画像照合。

    decode(row) はデータセットの row 行目の画像 (H, W, 3)（0〜255）を、
    render(obs_seq, positions) は指定位置の描画画像の列を返す。
    """
    picks = first_episode_per_combo(records)
    samples = []
    for name, i in picks.items():
        rows = np.flatnonzero(data['episode_index'] == i)
        rows = rows[np.argsort(data['frame_index'][rows], kind='stable')]
        key = f'ep{i}_obs'
        if key not in staging or not len(rows) or len(staging[key]) != len(rows):
            samples.append({'combo': name, 'episode': i, 'frame': None,
                            'mae': None, 'pass': False})
            continue
        positions = (0, len(rows) // 2, len(rows) - 1)
        for t, rendered in zip(positions, render(staging[key], positions)):
            decoded = np.asarray(decode(int(rows[t])), dtype=np.float32)
            rendered = np.asarray(rendered, dtype=np.float32)
            mae = (float(np.abs(decoded - rendered).mean())
                   if decoded.shape == rendered.shape else None)
            samples.append({
                'combo': name, 'episode': i, 'frame': t, 'mae': mae,
                'pass': mae is not None and MAE_MIN <= mae <= MAE_MAX})
    values = [s['mae'] for s in samples if s['mae'] is not None]
    outside = [s for s in samples if not s['pass']]
    items = {
        'combos_sampled': _item(len(picks), len(COMBINATIONS)),
        'samples_outside_range': _item(outside, []),
    }
    section = _section(items)
    section.update(
        range=[MAE_MIN, MAE_MAX], samples=samples,
        mae_min=min(values) if values else None,
        mae_max=max(values) if values else None,
        mae_mean=float(np.mean(values)) if values else None)
    return section


def load_dataset(root):
    """LeRobot v3 データセットの非画像の列と文を読む。"""
    import pyarrow.parquet as pq

    root = Path(root)
    tasks = pq.read_table(root / 'meta/tasks.parquet').to_pandas()
    meta = pq.read_table(root / 'meta/episodes',
                         columns=['episode_index', 'tasks']).to_pylist()
    columns = ['index', 'episode_index', 'frame_index', 'task_index',
               STATE_KEY, ACTION_KEY, DATASET_OBJECT_KEY]
    shards = sorted((root / 'data').glob('*/*.parquet'))
    rows = [pq.read_table(path, columns=columns) for path in shards]
    values = {k: np.concatenate([
        np.asarray(t[k].to_pylist()) for t in rows]) for k in columns}
    order = np.argsort(values.pop('index'), kind='stable')
    data = {k: v[order] for k, v in values.items()}
    for key in (STATE_KEY, ACTION_KEY, DATASET_OBJECT_KEY):
        data[key] = data[key].astype(np.float32)
    data['tasks'] = {int(i): str(s) for s, i in tasks['task_index'].items()}
    data['meta_tasks'] = [
        list(row['tasks']) for row in
        sorted(meta, key=lambda row: row['episode_index'])]
    return data


def run_image_check(dataset_root, records, staging, data):
    from lerobot.datasets.lerobot_dataset import LeRobotDataset

    from .render_episode import EpisodeRenderer, frames_from_raw_obs
    from .write_lerobot import IMAGE_KEY

    dataset = LeRobotDataset(repo_id='local/so101_pick_place_sim_v1',
                             root=dataset_root, video_backend='pyav')

    def decode(row):
        return dataset[row][IMAGE_KEY].permute(1, 2, 0).numpy() * 255

    with EpisodeRenderer() as renderer:
        def render(obs_seq, positions):
            frames = frames_from_raw_obs(obs_seq)
            return [renderer.render(frames[t]) for t in positions]

        return check_images(records, staging, data, decode, render)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--dataset', required=True)
    parser.add_argument('--staging', required=True)
    parser.add_argument('--out', required=True, help='結果 JSON の出力先')
    parser.add_argument('--per-combo', type=int, default=DEFAULT_PER_COMBO,
                        help='組み合わせごとの期待件数（登録値は 50）')
    args = parser.parse_args(argv)
    if args.per_combo < 1:
        parser.error('--per-combo must be positive')

    staging_dir = Path(args.staging)
    records = json.loads(
        (staging_dir / 'collection_summary.json').read_text())['episodes']
    data = load_dataset(args.dataset)
    with np.load(staging_dir / 'episodes.npz') as arrays:
        # NpzFile は参照のたびに展開するので、先に読み込んでおく。
        staging = {k: arrays[k] for k in arrays.files
                   if k.endswith(('_obs', '_act'))}

    columns = check_columns(records, staging, data)
    images = run_image_check(args.dataset, records, staging, data)
    result = {
        'dataset': args.dataset,
        'staging': args.staging,
        'expected': {
            'per_combo': args.per_combo,
            'episodes': args.per_combo * len(COMBINATIONS),
            'registered_per_combo': DEFAULT_PER_COMBO,
        },
        'condition2_images': images,
        'condition2_columns': columns,
        'condition3_counts': check_counts(records, data, args.per_combo),
        'condition4_records': check_records(
            records, lambda i: staging.get(f'ep{i}_obs'), data),
    }
    sections = [k for k in result if k.startswith('condition')]
    result['pass'] = all(result[k]['pass'] for k in sections)
    with open(args.out, 'w') as f:
        json.dump(result, f, indent=2, ensure_ascii=False)

    for name in sections:
        section = result[name]
        print(f'{name}: {"PASS" if section["pass"] else "FAIL"}')
        for item, value in section['items'].items():
            if not value['pass']:
                print(f'  NG {item}: expected={value["expected"]} '
                      f'actual={str(value["actual"])[:300]}')
    print(f'image MAE: n={len(images["samples"])} min={images["mae_min"]} '
          f'max={images["mae_max"]} mean={images["mae_mean"]}')
    if args.per_combo != DEFAULT_PER_COMBO:
        print(f'注意: 件数の期待値を per_combo={args.per_combo} に'
              '変えています（登録値ではありません）')
    print('CHECK', 'PASS' if result['pass'] else 'FAIL')
    return 0 if result['pass'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
