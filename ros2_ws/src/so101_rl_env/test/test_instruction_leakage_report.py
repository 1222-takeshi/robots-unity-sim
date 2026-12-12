"""指示の漏洩観測を、正式集合・登録値を含まない合成行で検証する。"""

import inspect

import pytest

from so101_rl_env.instruction_leakage_report import (
    instruction_leakage_report)
from so101_rl_env.task_templates import instruction_text


def _row(task_id='a', color='red', zone='blue', template='base',
         language='ja', execution=None, label=None):
    text = instruction_text({'color': color, 'zone_color': zone},
                            template_id=template, lang=language)
    return {'task_id': task_id, 'color': color, 'zone_color': zone,
            'template_id': template, 'language': language,
            'execution_text': text if execution is None else execution,
            'label_text': text if label is None else label}


def _report(rows, **overrides):
    settings = {'expected_count': len(rows),
                'forbidden_combinations': [('red', 'green')],
                'forbidden_template_ids': ['eval_e1']}
    settings.update(overrides)
    return instruction_leakage_report(rows, **settings)


def _ids(report, category):
    observation = report['observations'][category]
    assert observation['count'] == len(observation['task_ids'])
    return observation['task_ids']


def test_clean_rows_echo_declared_sets_without_verdict():
    rows = [_row(), _row('b', 'green', 'yellow', 'train_p1', 'en')]
    report = _report(rows, forbidden_combinations=[
        ('red', 'green'), ('blue', 'red')])
    assert report['schema_version'] == 1 and report['row_count'] == 2
    assert report['declared_forbidden_combinations'] == [
        ['blue', 'red'], ['red', 'green']]
    assert report['declared_forbidden_template_ids'] == ['eval_e1']
    assert all(not _ids(report, c) for c in report['observations'])
    assert not {'verdict', 'passed', 'clean'} & report.keys()


def test_each_leak_is_counted_in_every_category_it_hits():
    # 合成の禁止集合であり、正式な確保通り・評価専用集合ではない。
    other = instruction_text({'color': 'red', 'zone_color': 'blue'},
                             template_id='eval_e1', lang='ja')
    rows = [
        _row('combo', 'red', 'green'),
        _row('template', template='eval_e1'),
        _row('both', 'red', 'green', 'eval_e1'),
        # 実行だけ申告テンプレートと違う文面。
        _row('exec', execution=other),
        # 実行とラベルは一致するが、申告 ID の下に別の文面が入る。
        _row('swapped', execution=other, label=other),
        _row('empty', label=''),
    ]
    report = _report(rows)
    assert _ids(report, 'forbidden_combinations') == ['combo', 'both']
    assert _ids(report, 'forbidden_templates') == ['template', 'both']
    assert _ids(report, 'execution_label_mismatches') == ['exec', 'empty']
    assert _ids(report, 'execution_template_mismatches') == [
        'exec', 'swapped']
    assert _ids(report, 'label_template_mismatches') == [
        'swapped', 'empty']


def test_exact_text_and_explicit_empty_forbidden_sets():
    row = _row()
    row['label_text'] += ' '  # 空白だけの差も正規化せず不一致。
    report = _report([_row('x', 'red', 'green', 'eval_e1'), row],
                     forbidden_combinations=[],
                     forbidden_template_ids=[])
    assert report['declared_forbidden_combinations'] == []
    assert _ids(report, 'forbidden_combinations') == []
    assert _ids(report, 'forbidden_templates') == []
    assert _ids(report, 'execution_label_mismatches') == ['a']
    assert _ids(report, 'label_template_mismatches') == ['a']


def test_direction_regeneration_inputs_and_zero_rows():
    # 禁止は対象色から置き場色への順序付き組で、逆順は該当しない。
    wrong_color = instruction_text(
        {'color': 'green', 'zone_color': 'blue'},
        template_id='base', lang='ja')
    wrong_language = instruction_text(
        {'color': 'red', 'zone_color': 'blue'},
        template_id='base', lang='en')
    report = _report([
        _row('reverse', 'green', 'red'),
        _row('color', execution=wrong_color, label=wrong_color),
        _row('lang', execution=wrong_language, label=wrong_language)])
    assert _ids(report, 'forbidden_combinations') == []
    assert _ids(report, 'execution_label_mismatches') == []
    assert _ids(report, 'execution_template_mismatches') == [
        'color', 'lang']
    assert _ids(report, 'label_template_mismatches') == ['color', 'lang']
    empty = _report([])
    assert empty['row_count'] == 0
    assert all(not _ids(empty, c) for c in empty['observations'])


def test_no_implicit_defaults():
    parameters = inspect.signature(
        instruction_leakage_report).parameters
    assert all(p.default is inspect.Parameter.empty
               for p in parameters.values())
    with pytest.raises(TypeError):
        instruction_leakage_report([_row()])


@pytest.mark.parametrize('rows,overrides', [
    ([_row()], {'expected_count': 2}),
    ([_row()], {'expected_count': -1}),
    ([_row()], {'expected_count': True}),
    ([_row(), _row()], {}),  # task_id 重複
    ([{**_row(), 'extra': 1}], {}),
    ([{k: v for k, v in _row().items() if k != 'label_text'}], {}),
    ([_row(task_id=' ')], {}),
    ([{**_row(), 'color': 'pink'}], {}),
    ([{**_row(), 'zone_color': 1}], {}),
    ([{**_row(), 'template_id': 'unknown'}], {}),
    ([{**_row(), 'language': 'fr'}], {}),
    ([{**_row(), 'execution_text': None}], {}),
    ([_row()], {'forbidden_combinations': [('red', 'green')] * 2}),
    ([_row()], {'forbidden_combinations': [('red', 'pink')]}),
    ([_row()], {'forbidden_combinations': {('red', 'green')}}),
    ([_row()], {'forbidden_template_ids': ['eval_e1'] * 2}),
    ([_row()], {'forbidden_template_ids': ['unknown']}),
    ('not-rows', {'expected_count': 1}),
])
def test_structural_errors_are_rejected(rows, overrides):
    settings = {'expected_count': len(rows) if isinstance(rows, list) else 1,
                'forbidden_combinations': [('red', 'green')],
                'forbidden_template_ids': ['eval_e1']}
    settings.update(overrides)
    with pytest.raises(ValueError):
        instruction_leakage_report(rows, **settings)
