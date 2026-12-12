import json
import os

import pytest

from so101_eval import compare
from test_analyze import write_run

HERE = os.path.dirname(os.path.abspath(__file__))
HW = os.path.join(HERE, '..', 'config', 'criteria_hardware.yaml')


def run_dir(tmp_path, name, **kw):
    d = tmp_path / name
    d.mkdir()
    write_run(str(d), **kw)
    return str(d)


def test_identical_runs_pass_with_zero_difference(tmp_path):
    a = run_dir(tmp_path, 'a', tau=0.1)
    b = run_dir(tmp_path, 'b', tau=0.1)
    lines, result = compare.run(a, b)
    assert result == 'PASS' and lines[0] == 'compare: PASS'
    rows_a, _ = compare.evaluate(a, {})
    rows_b, _ = compare.evaluate(b, {})
    diffs = compare.compare(rows_a, rows_b)
    assert all(d[m] in (None, 0.0) for d in diffs for m, _ in compare.COMPARED)


def test_slower_response_gives_positive_settling_difference(tmp_path):
    a = run_dir(tmp_path, 'a', tau=0.1)
    b = run_dir(tmp_path, 'b', tau=0.4)
    rows_a, _ = compare.evaluate(a, {})
    rows_b, _ = compare.evaluate(b, {})
    per_joint = compare.summarize(compare.compare(rows_a, rows_b), rows_a, rows_b)
    s = per_joint['gripper']['settling_time_s']
    assert s['max_abs_diff'] > 0.5 and s['other_worst'] > s['ref_worst']


def test_default_criteria_fail_a_slow_run_but_hardware_criteria_accept_it(tmp_path):
    a = run_dir(tmp_path, 'a', tau=0.1)
    b = run_dir(tmp_path, 'b', tau=0.5)
    _, strict = compare.run(a, b)
    _, loose = compare.run(a, b, HW)
    assert strict == 'FAIL' and loose == 'PASS'


def test_a_failing_run_fails_the_comparison_even_under_hardware_criteria(tmp_path):
    a = run_dir(tmp_path, 'a', tau=0.1)
    b = run_dir(tmp_path, 'b', tau=0.1, overrun_deg=5.0)   # 5° の定常誤差（緩めた基準 2° も超える）
    lines, result = compare.run(a, b, HW)
    assert result == 'FAIL' and any(l.startswith('FAIL [other]') for l in lines)


def test_inputs_are_not_modified_and_output_is_written_elsewhere(tmp_path):
    a = run_dir(tmp_path, 'a', tau=0.1)
    b = run_dir(tmp_path, 'b', tau=0.2)
    before = sorted(os.listdir(a)), sorted(os.listdir(b))
    compare.run(a, b, HW, out_dir=str(tmp_path / 'out'))
    assert (sorted(os.listdir(a)), sorted(os.listdir(b))) == before
    payload = json.loads((tmp_path / 'out' / 'compare.json').read_text())
    assert payload['result'] == 'PASS' and payload['criteria']['steady_error_deg'] == 2.0
    assert 'compare: PASS' in (tmp_path / 'out' / 'compare.txt').read_text()


def test_different_sequences_cannot_be_compared(tmp_path):
    a = run_dir(tmp_path, 'a', tau=0.1, n_steps=2)
    b = run_dir(tmp_path, 'b', tau=0.1, n_steps=3)
    with pytest.raises(ValueError, match='different steps'):
        compare.run(a, b)
    assert compare.main([a, b]) == 2


def test_missing_files_are_an_error(tmp_path):
    a = run_dir(tmp_path, 'a', tau=0.1)
    assert compare.main([a, str(tmp_path / 'nope')]) == 2
    assert compare.main([a]) == 2


def test_exit_codes(tmp_path):
    a = run_dir(tmp_path, 'a', tau=0.1)
    b = run_dir(tmp_path, 'b', tau=0.1)
    c = run_dir(tmp_path, 'c', tau=0.1, overrun_deg=5.0)
    assert compare.main([a, b]) == 0
    assert compare.main([a, c]) == 1


def test_shipped_hardware_criteria_are_looser_and_valid():
    crit = compare.load_criteria(HW)
    from so101_eval import metrics
    for k, v in crit.items():
        assert v > metrics.DEFAULT_CRITERIA[k]


@pytest.mark.parametrize('text', ['foo: 1.0\n', 'steady_error_deg: -1\n', 'steady_error_deg: .inf\n', '[]\n', ''])
def test_invalid_criteria_files_are_rejected(tmp_path, text):
    p = tmp_path / 'c.yaml'
    p.write_text(text)
    with pytest.raises(ValueError):
        compare.load_criteria(str(p))


def test_per_run_criteria_overrides_are_not_carried_over(tmp_path):
    a = run_dir(tmp_path, 'a', tau=0.1)
    b = run_dir(tmp_path, 'b', tau=0.1, overrun_deg=5.0, run_extra={'criteria_overrides': {'steady_error_deg': 50.0}})
    # b 自身の上書き（50°）で通るはずの 5° 誤差も、共通の既定基準（1°）で FAIL になる
    _, result = compare.run(a, b)
    assert result == 'FAIL'
    _, summary = compare.evaluate(b, {})
    assert summary['result'] == 'FAIL'
    # CLI 指定の基準は両方に同じ値で当たる
    _, loose = compare.run(a, b, HW)
    assert loose == 'FAIL'
