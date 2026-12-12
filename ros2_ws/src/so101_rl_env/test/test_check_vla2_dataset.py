"""check_vla2_dataset の件数・分離・記録・列・画像の照合のテスト。"""

import numpy as np
import pytest

from so101_rl_env import check_vla2_dataset as ck
from so101_rl_env.collect_demos import split_obs
from so101_rl_env.collect_vla2 import COMBINATIONS, template_id_for
from so101_rl_env.pickplace import COLORS, ZONES
from so101_rl_env.task_templates import instruction_text

LENGTH = 3


def _fake(per_combo=50):
    """条件をすべて満たす小さい偽データ（records, staging, data）。"""
    records, staging, sentences = [], {}, []
    for k in range(per_combo):
        for c, (color, zone) in enumerate(COMBINATIONS):
            i = len(records)
            template_id = template_id_for(c, k)
            task = instruction_text(
                {'color': color, 'zone_color': zone}, template_id)
            records.append({'color': color, 'zone_color': zone,
                            'task': task, 'template_id': template_id})
            obs = np.zeros((LENGTH, 20), dtype=np.float32)
            obs[:, 0] = np.arange(LENGTH) + i
            obs[:, 12 + COLORS.index(color)] = 1
            obs[:, 16:19] = ZONES[zone]
            staging[f'ep{i}_obs'] = obs
            staging[f'ep{i}_act'] = np.full((LENGTH, 6), i, dtype=np.float32)
            sentences.append(task)
    tasks = {n: s for n, s in enumerate(dict.fromkeys(sentences))}
    index = {s: n for n, s in tasks.items()}
    split = [split_obs(o, include_relative=True)
             for i in range(len(records)) for o in staging[f'ep{i}_obs']]
    data = {
        'tasks': tasks,
        'meta_tasks': [[s] for s in sentences],
        'episode_index': np.repeat(np.arange(len(records)), LENGTH),
        'frame_index': np.tile(np.arange(LENGTH), len(records)),
        'task_index': np.repeat([index[s] for s in sentences], LENGTH),
        'observation.state': np.stack([s for s, _ in split]),
        'observation.object_state': np.stack([o for _, o in split]),
        'action': np.concatenate(
            [staging[f'ep{i}_act'] for i in range(len(records))]),
    }
    return records, staging, data


def _failed(section):
    return {k for k, v in section['items'].items() if not v['pass']}


def _records(records, staging, data):
    return ck.check_records(
        records, lambda i: staging.get(f'ep{i}_obs'), data)


def test_expected_sentences_at_registered_size():
    assert len(ck.sentence_table()) == 16 * 6
    assert len(ck.expected_sentences(50)) == 48
    assert len(ck.expected_sentences(2)) == 24


@pytest.mark.parametrize('per_combo', [2, 50])
def test_valid_data_passes(per_combo):
    records, staging, data = _fake(per_combo)
    counts = ck.check_counts(records, data, per_combo)
    assert counts['pass'], _failed(counts)
    assert counts['items']['per_template_from_sentences']['actual'] == {
        t: per_combo * 3
        for t in ('base', 'train_p1', 'train_p2', 'train_p3')}
    assert _records(records, staging, data)['pass']
    assert ck.check_columns(records, staging, data)['pass']


def test_counts_fail_for_wrong_expected_size():
    records, _, data = _fake(2)
    assert {'episodes_in_staging', 'per_combo_from_records'} <= _failed(
        ck.check_counts(records, data, 50))


@pytest.mark.parametrize('where, item', [
    ('tasks', 'eval_sentences_in_tasks_parquet'),
    ('meta_tasks', 'eval_sentences_in_meta_episodes'),
])
def test_counts_detect_eval_sentence_by_string(where, item):
    records, _, data = _fake(4)
    text = instruction_text({'color': 'red', 'zone_color': 'red'}, 'eval_e1')
    if where == 'tasks':
        data['tasks'][999] = text
    else:
        data['meta_tasks'][0].append(text)
    # 記録の template_id は学習用のままでも、文字列で検出する。
    assert item in _failed(ck.check_counts(records, data, 4))


def test_counts_detect_held_out_combination_and_unknown_sentence():
    records, _, data = _fake(4)
    held = instruction_text({'color': 'red', 'zone_color': 'green'}, 'base')
    data['tasks'][0] = held
    failed = _failed(ck.check_counts(records, data, 4))
    assert {'held_out_in_sentences', 'tasks_parquet_sentence_set',
            'per_combo_from_sentences'} <= failed
    records[0]['zone_color'] = 'green'
    assert 'held_out_in_records' in _failed(
        ck.check_counts(records, data, 4))


@pytest.mark.parametrize('key', ck.RECORD_KEYS)
def test_records_detect_missing_key(key):
    records, staging, data = _fake(1)
    del records[3][key]
    section = _records(records, staging, data)
    assert section['items']['record_keys_present']['actual'] == [3]
    assert not section['pass']


def test_records_detect_mismatches():
    records, staging, data = _fake(1)
    records[0]['template_id'] = 'train_p2'          # 文と ID の不一致
    data['task_index'][LENGTH * 1 + 2] = 0          # 1 フレームだけ別の文
    staging['ep2_obs'][1, 16:19] = ZONES['green']   # 置き場の位置
    staging['ep3_obs'][0, 12:16] = [0, 0, 0, 1]     # 対象色
    items = _records(records, staging, data)['items']
    assert items['task_matches_template']['actual'] == [0]
    assert items['dataset_task_index_matches']['actual'] == [1]
    assert items['staging_zone_position_matches']['actual'] == [2]
    assert items['staging_color_onehot_matches']['actual'] == [3]


@pytest.mark.parametrize('key', [
    'observation.state', 'observation.object_state', 'action'])
def test_columns_detect_single_value_difference(key):
    records, staging, data = _fake(1)
    data[key][LENGTH * 5 + 1, -1] += 1e-3
    section = ck.check_columns(records, staging, data)
    assert _failed(section) == {f'mismatched_episodes:{key}'}


def test_columns_detect_missing_frame():
    records, staging, data = _fake(1)
    staging['ep0_obs'] = staging['ep0_obs'][:-1]
    assert 'mismatched_episodes:frame_count' in _failed(
        ck.check_columns(records, staging, data))


@pytest.mark.parametrize('offset, passed', [
    (1.0, False), (1.2, True), (3.27, True), (3.4, False)])
def test_image_range_and_sampling(offset, passed):
    records, staging, data = _fake(2)
    rows = []

    def decode(row):
        rows.append(row)
        return np.full((2, 2, 3), offset)

    section = ck.check_images(
        records, staging, data, decode,
        lambda obs, positions: [np.zeros((2, 2, 3))] * len(positions))
    assert section['pass'] is passed
    assert len(section['samples']) == 36
    # 各組み合わせの先頭エピソードの先頭・中央・末尾を読む。
    assert rows == list(range(12 * LENGTH))


def test_image_check_fails_when_a_combo_is_missing():
    records, staging, data = _fake(1)
    section = ck.check_images(
        records[:-1], staging, data, lambda row: np.full((2, 2, 3), 2.0),
        lambda obs, positions: [np.zeros((2, 2, 3))] * len(positions))
    assert _failed(section) == {'combos_sampled'}
