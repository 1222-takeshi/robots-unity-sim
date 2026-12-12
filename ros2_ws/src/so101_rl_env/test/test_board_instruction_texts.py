"""合成設定で盤面指示文の生成と拒否条件を確かめる。

ここでの件数、組み合わせ、テンプレート、言語は合成テスト用の明示値で、
正式な設定値を定めるものではない。
"""

from copy import deepcopy

import pytest

from so101_rl_env import board_instruction_texts as bit


_DEFAULT = object()


def _board():
    return {'group_id': 'g', 'color': 'red', 'block_pos': [0.1, 0.2, 0.02]}


def _config():
    return {
        'expected_count': 2,
        'allowed_combinations': [
            ('red', 'blue'), ['red', 'yellow'], ('blue', 'blue')],
        'forbidden_combinations': [('red', 'green')],
        'allowed_template_ids': ['base', 'train_p1', 'train_p3'],
        'forbidden_template_ids': ['eval_e1'],
        'assignments': [
            {'instruction_id': 'to-blue', 'zone_color': 'blue',
             'template_id': 'train_p1'},
            {'instruction_id': 'to-yellow', 'zone_color': 'yellow',
             'template_id': 'train_p1'},
        ],
        'language': 'ja',
    }


def _call(board=_DEFAULT, **overrides):
    return bit.generate_board_instruction_texts(
        _board() if board is _DEFAULT else board,
        **{**_config(), **overrides})


def test_foreign_colors_same_template_and_order_are_preserved():
    board, config = _board(), _config()
    before = deepcopy((board, config))
    result = bit.generate_board_instruction_texts(board, **config)
    # 同一テンプレートでも置き場ごとに、対象色と置き場色が独立に入る。
    assert result == [
        {'group_id': 'g', 'instruction_id': 'to-blue',
         'block_pos': [0.1, 0.2, 0.02], 'color': 'red',
         'zone_color': 'blue', 'template_id': 'train_p1',
         'language': 'ja',
         'task_text': '赤色のブロックを青色の置き場に置く'},
        {'group_id': 'g', 'instruction_id': 'to-yellow',
         'block_pos': [0.1, 0.2, 0.02], 'color': 'red',
         'zone_color': 'yellow', 'template_id': 'train_p1',
         'language': 'ja',
         'task_text': '赤色のブロックを黄色の置き場に置く'},
    ]
    result[0]['block_pos'][0] = 9
    assert result[1]['block_pos'][0] == 0.1
    assert (board, config) == before


def test_language_selects_the_corresponding_templates():
    assignments = _config()['assignments']
    assignments[1]['template_id'] = 'train_p3'
    result = _call(assignments=assignments, language='en')
    assert [row['language'] for row in result] == ['en', 'en']
    assert [row['task_text'] for row in result] == [
        'Place the red block in the blue zone.',
        'To the yellow zone, carry the red block.',
    ]
    assert [row['instruction_id'] for row in result] == [
        'to-blue', 'to-yellow']


def test_count_and_assignment_come_from_configuration():
    result = _call(
        expected_count=1, allowed_combinations=[('red', 'red')],
        forbidden_combinations=[], forbidden_template_ids=[],
        assignments=[{'instruction_id': 'only', 'zone_color': 'red',
                      'template_id': 'base'}])
    assert [(row['instruction_id'], row['task_text']) for row in result] == [
        ('only', '赤色のブロックを赤色の置き場へ運ぶ')]


def test_template_and_language_are_passed_explicitly(monkeypatch):
    calls = []
    original = bit.instruction_text

    def recording(task, **kwargs):
        calls.append((dict(task), kwargs))
        return original(task, **kwargs)

    monkeypatch.setattr(bit, 'instruction_text', recording)
    _call(language='en')
    # instruction_text() の既定（base / ja）には頼らない。
    assert [kwargs for _, kwargs in calls] == [
        {'template_id': 'train_p1', 'lang': 'en'}] * 2
    assert [task['zone_color'] for task, _ in calls] == ['blue', 'yellow']


@pytest.mark.parametrize('language', [
    'fr', '', 'JA', None, 1, True, ['ja'], {'ja'},
    type('Language', (str,), {})('ja'),
])
def test_unknown_language_is_rejected(language):
    with pytest.raises(ValueError, match='言語が未知'):
        _call(language=language)


@pytest.mark.parametrize('patch,match', [
    ({'zone_color': 'green'}, '禁止された組み合わせ'),
    ({'zone_color': 'red'}, '許可されていない組み合わせ'),
    ({'template_id': 'eval_e1'}, '禁止されたテンプレート'),
    ({'template_id': 'train_p2'}, '許可されていないテンプレート'),
])
def test_expansion_validation_cannot_be_bypassed(patch, match):
    assignments = _config()['assignments']
    assignments[1].update(patch)
    with pytest.raises(ValueError, match=match):
        _call(assignments=assignments)


@pytest.mark.parametrize('overrides', [
    {'expected_count': 1},
    {'expected_count': 3},
    {'assignments': _config()['assignments'][:1]},
    {'assignments': _config()['assignments'] + [
        {'instruction_id': 'more', 'zone_color': 'red',
         'template_id': 'base'}]},
])
def test_count_mismatch_is_rejected_by_expansion(overrides):
    with pytest.raises(ValueError, match='件数が一致しません'):
        _call(**overrides)


def test_pre_expanded_rows_are_not_accepted():
    # 展開済みの形の行を割当として渡しても、検証を迂回できない。
    rows = [{**_board(), 'instruction_id': 'x', 'zone_color': 'green',
             'template_id': 'eval_e1'},
            {**_board(), 'instruction_id': 'y', 'zone_color': 'blue',
             'template_id': 'base'}]
    with pytest.raises(ValueError, match='割当のキー'):
        _call(assignments=rows)


def test_duplicate_generated_text_is_rejected(monkeypatch):
    # 現行テンプレートは全組み合わせで相異なるため、生成部を差し替えて
    # 将来の文面追加でも効く重複ガード自体を確かめる。
    monkeypatch.setattr(
        bit, 'instruction_text', lambda task, **kwargs: '同じ指示文')
    with pytest.raises(ValueError, match='指示文が重複'):
        _call()


@pytest.mark.parametrize('missing', list(_config()))
def test_every_setting_is_required(missing):
    config = _config()
    del config[missing]
    with pytest.raises(TypeError):
        bit.generate_board_instruction_texts(_board(), **config)
