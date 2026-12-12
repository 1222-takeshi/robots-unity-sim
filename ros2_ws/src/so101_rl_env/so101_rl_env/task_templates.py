"""指定置き場つきタスクの指示文テンプレート。

対象色 {block} と置き場色 {zone} を独立に差し込む。日本語を正とし、
英語は同じ差し込み構造の対応案。base は両色が同じとき
collect_demos.task_text の文と一致する。

評価専用のテンプレート（ID が eval_ で始まるもの）は、学習データと
学習中の確認のどちらにも使わない。文面はデータ生成の前に固定した
もので、生成後は変えない。
"""

from .collect_demos import COLOR_JA

COLOR_NAMES = {
    'ja': COLOR_JA,
    'en': {'red': 'red', 'green': 'green', 'blue': 'blue',
           'yellow': 'yellow'},
}

TRAIN_TEMPLATE_IDS = ('base', 'train_p1', 'train_p2', 'train_p3')
EVAL_TEMPLATE_IDS = ('eval_e1', 'eval_e2')
TEMPLATE_IDS = TRAIN_TEMPLATE_IDS + EVAL_TEMPLATE_IDS

TEMPLATES = {
    'ja': {
        'base': '{block}色のブロックを{zone}色の置き場へ運ぶ',
        'train_p1': '{block}色のブロックを{zone}色の置き場に置く',
        'train_p2': '{block}色のブロックを{zone}色の置き場まで移動する',
        'train_p3': '{zone}色の置き場へ{block}色のブロックを運ぶ',
        'eval_e1': '{zone}色の置き場に{block}色のブロックを移して',
        'eval_e2': '{block}色の立方体を{zone}色のエリアまで届ける',
    },
    'en': {
        'base': 'Carry the {block} block to the {zone} zone.',
        'train_p1': 'Place the {block} block in the {zone} zone.',
        'train_p2': 'Move the {block} block over to the {zone} zone.',
        'train_p3': 'To the {zone} zone, carry the {block} block.',
        'eval_e1': 'Transfer the {block} block into the {zone} zone.',
        'eval_e2': 'Deliver the {block} cube to the {zone} area.',
    },
}


def instruction_text(task, template_id='base', lang='ja'):
    """タスクの指示文を返す。zone_color を省略した場合は color と同じ。"""
    names = COLOR_NAMES[lang]
    return TEMPLATES[lang][template_id].format(
        block=names[task['color']],
        zone=names[task.get('zone_color', task['color'])])
