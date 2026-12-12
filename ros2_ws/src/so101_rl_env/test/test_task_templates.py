"""指示文テンプレートの単体テスト。

トークン数の確認は、transformers と固定リビジョンのトークナイザが
ローカルにある環境だけで実行する（ない場合は skip）。
"""

import itertools

import pytest

from so101_rl_env.collect_demos import task_text
from so101_rl_env.eval_vla import BACKBONE_REVISION
from so101_rl_env.pickplace import COLORS
from so101_rl_env.task_templates import (EVAL_TEMPLATE_IDS, TEMPLATE_IDS,
                                         TEMPLATES, TRAIN_TEMPLATE_IDS,
                                         instruction_text)

TOKENIZER_REPO = 'HuggingFaceTB/SmolVLM2-500M-Video-Instruct'
TOKENIZER_REVISION = '4cde9d208e19519c36917aa170fffc7e381aa0ad'
MAX_TOKENS = 48


def _sentences(lang):
    return [instruction_text({'color': color, 'zone_color': zone},
                             template_id, lang)
            for template_id in TEMPLATE_IDS
            for color, zone in itertools.product(COLORS, COLORS)]


def test_template_ids_and_split():
    assert TRAIN_TEMPLATE_IDS == ('base', 'train_p1', 'train_p2', 'train_p3')
    assert EVAL_TEMPLATE_IDS == ('eval_e1', 'eval_e2')
    assert all(not i.startswith('eval_') for i in TRAIN_TEMPLATE_IDS)
    assert all(i.startswith('eval_') for i in EVAL_TEMPLATE_IDS)
    for lang in ('ja', 'en'):
        assert tuple(TEMPLATES[lang]) == TEMPLATE_IDS


def test_japanese_templates_are_fixed():
    assert TEMPLATES['ja'] == {
        'base': '{block}色のブロックを{zone}色の置き場へ運ぶ',
        'train_p1': '{block}色のブロックを{zone}色の置き場に置く',
        'train_p2': '{block}色のブロックを{zone}色の置き場まで移動する',
        'train_p3': '{zone}色の置き場へ{block}色のブロックを運ぶ',
        'eval_e1': '{zone}色の置き場に{block}色のブロックを移して',
        'eval_e2': '{block}色の立方体を{zone}色のエリアまで届ける',
    }


@pytest.mark.parametrize('color', COLORS)
def test_base_matches_current_sentence_for_same_color(color):
    assert instruction_text({'color': color}) == task_text(color)
    assert instruction_text(
        {'color': color, 'zone_color': color}) == task_text(color)


def test_colors_are_inserted_independently():
    task = {'color': 'red', 'zone_color': 'green'}
    assert instruction_text(task) == '赤色のブロックを緑色の置き場へ運ぶ'
    assert instruction_text(task, 'train_p3') == '緑色の置き場へ赤色のブロックを運ぶ'
    assert (instruction_text(task, lang='en')
            == 'Carry the red block to the green zone.')


@pytest.mark.parametrize('lang', ('ja', 'en'))
def test_all_sentences_are_distinct(lang):
    sentences = _sentences(lang)
    assert len(sentences) == 96
    assert len(set(sentences)) == 96


def test_sentences_fit_token_limit():
    transformers = pytest.importorskip('transformers')
    try:
        tokenizer = transformers.AutoTokenizer.from_pretrained(
            TOKENIZER_REPO, revision=TOKENIZER_REVISION,
            local_files_only=True)
    except (OSError, ValueError, ImportError) as exc:
        pytest.skip(f'トークナイザがローカルにありません: {exc}')
    assert TOKENIZER_REVISION == BACKBONE_REVISION
    for lang in ('ja', 'en'):
        # SmolVLA の前処理は末尾に改行を足してからトークン化する。
        lengths = [len(tokenizer(text + '\n')['input_ids'])
                   for text in _sentences(lang)]
        print(f'{lang}: min={min(lengths)} max={max(lengths)}')
        assert max(lengths) <= MAX_TOKENS
