"""Tests for summarize_unity_results.py (no Unity needed)."""
import json

import pytest

import summarize_unity_results as s


def run_xml(total, passed, failed=0, inconclusive=0, skipped=0, cases=""):
    return (f'<test-run id="2" total="{total}" passed="{passed}" failed="{failed}" '
            f'inconclusive="{inconclusive}" skipped="{skipped}">{cases}</test-run>')


PASSED = run_xml(2, 2, cases='<test-case fullname="Robots.X.Tests.FooTests.A" result="Passed"/>'
                 '<test-case fullname="Robots.X.Tests.FooTests.B" result="Passed"/>')
FAILED = run_xml(3, 1, failed=1, inconclusive=1, cases=(
    '<test-case fullname="Robots.DiffDrive.Tests.VirtualPicoServerTests.A" '
    'classname="Robots.DiffDrive.Tests.VirtualPicoServerTests" result="Failed" label="Error">'
    '<failure><message><![CDATA[SocketException: refused\nsecond line]]></message></failure></test-case>'
    '<test-case fullname="Robots.X.Tests.MathTests.B(1)" result="Passed"/>'
    '<test-case fullname="Robots.X.Tests.MathTests.C" result="Inconclusive">'
    '<reason><message>not released</message></reason></test-case>'))


@pytest.fixture
def xml(tmp_path):
    def write(text):
        p = tmp_path / "results.xml"
        p.write_text(text)
        return p
    return write


def test_passed_run(xml):
    r = s.summarize(xml(PASSED), 0)
    assert r["category"] == "tests_passed"
    assert r["counts"]["total"] == 2 and r["failures"] == []


def test_failures_keep_first_line_and_editmode_hint(xml):
    r = s.summarize(xml(FAILED), 2)
    assert r["category"] == "test_failures"
    first, second = r["failures"]
    assert (first["label"], first["message"]) == ("Error", "SocketException: refused")
    assert "127.0.0.1" in first["env_hint"]
    assert (second["result"], second["message"], second["env_hint"]) == ("Inconclusive", "not released", "")


def test_only_skipped_is_not_a_pass(xml):
    assert s.summarize(xml(run_xml(1, 0, skipped=1)), 0)["category"] == "only_skipped"


def test_zero_tests_is_not_a_pass(xml):
    assert s.summarize(xml(run_xml(0, 0)), 0)["category"] == "no_tests_run"


def test_timeout_wins_even_with_passing_xml(xml):
    assert s.summarize(xml(PASSED), 0, timed_out=True)["category"] == "timeout"


def test_nonzero_exit_code_with_passing_xml(xml):
    assert s.summarize(xml(PASSED), 3)["category"] == "exit_code_nonzero"


def test_missing_and_unreadable_xml(tmp_path, xml):
    assert s.summarize(tmp_path / "none.xml", 1)["category"] == "no_results"
    assert s.summarize(xml("<oops"), 3)["category"] == "results_unreadable"
    assert s.summarize(xml("<test-run total='1'/>"), 0)["category"] == "results_unreadable"


@pytest.mark.parametrize("text", [
    run_xml(2, 5),                    # passed exceeds total
    run_xml(-1, 1),                   # negative total
    run_xml(1, 2, failed=-1),         # negative part, sum matches total
    run_xml(3, 1),                    # parts fall short of total
])
def test_inconsistent_counts_are_unreadable(xml, text):
    r = s.summarize(xml(text), 0)
    assert r["category"] == "results_unreadable" and "counts" not in r


def test_unreadable_file_is_not_a_crash(tmp_path, xml):
    p = xml(PASSED)
    p.chmod(0)
    try:
        r = s.summarize(p, 0)
    finally:
        p.chmod(0o644)
    if r["category"] == "tests_passed":
        pytest.skip("permissions not enforced (running as root)")
    assert r["category"] == "results_unreadable"


def test_no_playmode_hints():
    assert not any(k.startswith("InvertedPendulum") or "E2E" in k for k in s.ENV_HINTS)


def test_main_writes_json_and_requires_exit_code(tmp_path, xml, capsys):
    out = tmp_path / "summary.json"
    s.main(["--results", str(xml(PASSED)), "--exit-code", "0", "--out", str(out)])
    assert json.loads(out.read_text())["category"] == "tests_passed"
    assert "category=tests_passed" in capsys.readouterr().err
    with pytest.raises(SystemExit):
        s.main(["--results", str(xml(PASSED))])
