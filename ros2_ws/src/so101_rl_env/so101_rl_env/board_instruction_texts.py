"""盤面の指示割当を検証したうえで、明示された言語の指示文を付ける。"""

from .board_instructions import expand_board_instructions
from .exclusion_manifest import _require
from .task_templates import TEMPLATES, instruction_text


def generate_board_instruction_texts(
        board, *, expected_count, allowed_combinations,
        forbidden_combinations, allowed_template_ids,
        forbidden_template_ids, assignments, language):
    """盤面の指示割当を検証し、各行に言語と指示文を付けて返す。

    件数、許可・禁止の組み合わせとテンプレート、割当、言語はすべて
    呼び出し側が明示し、暗黙の既定値は持たない。指示行は必ず
    expand_board_instructions() の検証を通して得るため、検証済みでない
    行を直接受け取る入口はない。言語は既存 TEMPLATES にあるものだけを
    受け付け、それ以外は ValueError。指示文は既存 instruction_text() の
    固定済みテンプレートで、割当のテンプレートと明示された言語を
    必ず渡して生成し、その既定値には頼らない。同一盤面内で生成文が
    重複した場合も ValueError。返る行は展開結果の順序と内容を保ち、
    language と task_text が加わる。

    保証するのは入力設定と割当の整合性と指示文の生成のみで、設定
    そのものの正しさ、盤面抽選、初期位置から置き場までの距離条件、
    教師実行、予約や収集への配線は検証しない。
    """
    _require(type(language) is str and language in TEMPLATES,
             '言語が未知です')
    rows = expand_board_instructions(
        board, expected_count=expected_count,
        allowed_combinations=allowed_combinations,
        forbidden_combinations=forbidden_combinations,
        allowed_template_ids=allowed_template_ids,
        forbidden_template_ids=forbidden_template_ids,
        assignments=assignments)
    seen, result = set(), []
    for row in rows:
        text = instruction_text(
            row, template_id=row['template_id'], lang=language)
        _require(text not in seen,
                 '同一盤面内で指示文が重複しています')
        seen.add(text)
        result.append({**row, 'language': language, 'task_text': text})
    return result
