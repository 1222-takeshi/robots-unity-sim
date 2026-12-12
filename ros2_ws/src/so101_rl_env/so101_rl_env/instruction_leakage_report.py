"""指示行の禁止集合と実行・ラベル文面を、合否を付けずに観測する。

位置の重複・予約・破棄タスクの機械連携は除外マニフェスト、位置予約
台帳、最終位置照合が、最近傍距離は最近傍距離報告が、盤面割当時の
許可・禁止の拒否は盤面指示展開がそれぞれ担う。ここで足すのは、生成
済みの行（回復実演を含む）を後から読み直すときの観測だけである。
宣言された禁止組み合わせ・禁止テンプレートへの該当、実行文面と
ラベル文面の不一致に加え、両文面が一致していても申告テンプレート・
色・言語から既存テンプレートで再生成した文と違う行を別々に数える。
これにより、許可されたテンプレート ID の下に別の文面が入る取り違え
も件数に残る。

禁止集合の具体値と件数はコードに置かず、すべて呼び出し側の明示と
する（禁止なし・0 行も明示できる）。言語は行ごとに明示し、既存
テンプレートが対応する言語だけを再生成の対象として受理する。文面の比較は正規化
しない完全一致で、閾値・合否は返さない。構造の不正だけを ValueError
とし、該当行は例外にせず観測として返す。入力行の真正性、文面が実際に
方策や学習へ渡ったこと、位置・層・種は検証しない。
"""

from .board_adoption import _require_text
from .board_instructions import _combinations, _known, _sequence, _templates
from .exclusion_manifest import _require
from .pickplace import COLORS
from .task_templates import TEMPLATES, TEMPLATE_IDS, instruction_text

SCHEMA_VERSION = 1
_ROW_KEYS = {'task_id', 'color', 'zone_color', 'template_id', 'language',
             'execution_text', 'label_text'}
_CATEGORIES = ('forbidden_combinations', 'forbidden_templates',
               'execution_label_mismatches',
               'execution_template_mismatches',
               'label_template_mismatches')


def instruction_leakage_report(rows, *, expected_count,
                               forbidden_combinations,
                               forbidden_template_ids):
    """明示された禁止集合に対する行単位の観測を返す。

    ``rows`` の各行は task_id・color・zone_color・template_id・
    language・execution_text・label_text を過不足なく持つ辞書。
    ``expected_count`` との不一致、task_id の重複、未知の色・
    テンプレート・言語、禁止集合内の重複や未知値は ValueError。
    空文字の文面は構造不正ではなく再生成文との不一致として数える。
    観測の task_id は入力順で、1 行は該当する全区分に数える。
    """
    _require(type(expected_count) is int and expected_count >= 0,
             'expected_countには0以上の整数が必要です')
    banned_combos = _combinations(
        forbidden_combinations, 'forbidden_combinations')
    banned_templates = _templates(
        forbidden_template_ids, 'forbidden_template_ids')
    rows = _sequence(rows, 'rows')
    _require(len(rows) == expected_count, '行数が期待と一致しません')

    found = {category: [] for category in _CATEGORIES}
    seen = set()
    for row in rows:
        _require(isinstance(row, dict) and row.keys() == _ROW_KEYS,
                 '行のキーが一致しません')
        _require_text(row['task_id'], 'task_id')
        _require(row['task_id'] not in seen, 'task_idに重複があります')
        seen.add(row['task_id'])
        _require(all(_known(row[key], COLORS)
                     for key in ('color', 'zone_color')),
                 '未知の色があります')
        _require(_known(row['template_id'], TEMPLATE_IDS),
                 'テンプレートが未知です')
        _require(_known(row['language'], TEMPLATES), '言語が未知です')
        _require(all(type(row[key]) is str
                     for key in ('execution_text', 'label_text')),
                 '文面には文字列が必要です')
        expected = instruction_text(
            row, template_id=row['template_id'], lang=row['language'])
        checks = {
            'forbidden_combinations':
                (row['color'], row['zone_color']) in banned_combos,
            'forbidden_templates':
                row['template_id'] in banned_templates,
            'execution_label_mismatches':
                row['execution_text'] != row['label_text'],
            'execution_template_mismatches':
                row['execution_text'] != expected,
            'label_template_mismatches':
                row['label_text'] != expected,
        }
        for category, hit in checks.items():
            if hit:
                found[category].append(row['task_id'])
    return {
        'schema_version': SCHEMA_VERSION,
        'row_count': len(rows),
        'declared_forbidden_combinations':
            [list(combo) for combo in sorted(banned_combos)],
        'declared_forbidden_template_ids': sorted(banned_templates),
        'observations': {
            category: {'count': len(ids), 'task_ids': ids}
            for category, ids in found.items()},
    }
