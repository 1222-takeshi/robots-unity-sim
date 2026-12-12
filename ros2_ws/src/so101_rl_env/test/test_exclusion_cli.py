"""検証付き除外マニフェストの既存収集 CLI 配線を合成入力で検証する。"""

import argparse
import hashlib
import json

import pytest

from so101_rl_env import collect_vla2 as cv
from so101_rl_env import collect_vla5
from so101_rl_env.exclusion_manifest import build_exclusion_manifest

A, B, C = [0.2, 0.01, 0.02], [0.2, 0.02, 0.02], [0.2, 0.03, 0.02]


def _sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def _write(path, data):
    path.write_text(json.dumps(data), encoding='utf-8')
    return path


@pytest.fixture
def files(tmp_path):
    """tasks と episodes の出典（位置 B を共有）とマニフェストを作る。"""
    tasks = _write(tmp_path / 'tasks.json',
                   {'tasks': [{'block_pos': p} for p in (A, B)]})
    episodes = _write(tmp_path / 'episodes.json',
                      {'episodes': [{'block_pos': p} for p in (B, C)]})
    manifest = build_exclusion_manifest([
        {'source_id': '甲', 'path': tasks, 'expected_key': 'tasks',
         'expected_sha256': _sha(tasks), 'expected_rows': 2},
        {'source_id': '乙', 'path': episodes, 'expected_key': 'episodes',
         'expected_sha256': _sha(episodes), 'expected_rows': 2}])
    return {'tasks': tasks, 'episodes': episodes,
            'manifest': _write(tmp_path / 'manifest.json', manifest)}


def _argv(files, **override):
    values = {'manifest': str(files['manifest']),
              'sha256': _sha(files['manifest']),
              'sources': [f"甲={files['tasks']}", f"乙={files['episodes']}"]}
    values.update(override)
    argv = []
    if values['manifest'] is not None:
        argv += ['--exclusion-manifest', values['manifest']]
    if values['sha256'] is not None:
        argv += ['--exclusion-manifest-sha256', values['sha256']]
    for source in values['sources']:
        argv += ['--exclusion-source', source]
    return argv


def _resolve(argv):
    parser = argparse.ArgumentParser()
    cv.add_exclusion_arguments(parser)
    return cv.resolve_excluded_positions(parser.parse_args(argv))


def test_verified_manifest_positions_and_provenance(files):
    positions, provenance = _resolve(_argv(files, sha256=_sha(
        files['manifest']).upper()))
    assert positions == {cv.position_key(p) for p in (A, B, C)}
    assert provenance['sha256'] == _sha(files['manifest'])
    assert provenance['excluded_positions'] == 3
    assert list(provenance['sources']) == ['乙', '甲']  # ID 順で決定的
    assert provenance['sources']['乙'] == {
        'path': str(files['episodes']), 'key': 'episodes',
        'sha256': _sha(files['episodes']), 'rows': 2,
        'unique_positions': 2}
    json.dumps(provenance)  # 集計 JSON へそのまま残せる


def test_legacy_and_empty_routes_are_unchanged(files):
    assert _resolve([]) == (set(), None)
    positions, provenance = _resolve(['--exclude', str(files['tasks'])])
    assert positions == {cv.position_key(p) for p in (A, B)}
    assert provenance is None


@pytest.mark.parametrize('override', [
    {'sha256': None}, {'manifest': None}, {'sources': []},
    {'manifest': None, 'sources': []}, {'sha256': None, 'sources': []},
])
def test_partial_manifest_arguments_are_rejected(files, override):
    with pytest.raises(ValueError, match='すべて明示'):
        _resolve(_argv(files, **override))


def test_mixing_legacy_and_manifest_is_rejected(files):
    with pytest.raises(ValueError, match='併用できません'):
        _resolve(['--exclude', str(files['tasks']), *_argv(files)])


@pytest.mark.parametrize('source', ['甲', '=x.json', '甲=', ''])
def test_malformed_source_is_rejected(files, source):
    with pytest.raises(ValueError, match='ID=PATH'):
        _resolve(_argv(files, sources=[source]))


def test_duplicate_missing_and_extra_sources_are_rejected(files):
    good = _argv(files)
    for argv in ([*good, '--exclusion-source', f"甲={files['tasks']}"],
                 _argv(files, sources=[f"甲={files['tasks']}"]),
                 _argv(files, sources=[f"甲={files['tasks']}",
                                       f"乙={files['episodes']}",
                                       f"丙={files['tasks']}"])):
        with pytest.raises(ValueError):
            _resolve(argv)


@pytest.mark.parametrize('sha256', ['0' * 64, 'abc', 'g' * 64])
def test_wrong_or_malformed_manifest_sha256_is_rejected(files, sha256):
    with pytest.raises(ValueError):
        _resolve(_argv(files, sha256=sha256))


def test_tampered_source_is_rejected(files):
    _write(files['tasks'], {'tasks': [{'block_pos': A}, {'block_pos': C}]})
    with pytest.raises(ValueError, match='指紋'):
        _resolve(_argv(files))


def test_internally_inconsistent_manifest_is_rejected(files):
    # 指紋が合っていても positions だけは信じない（申告件数を再計算）。
    data = json.loads(files['manifest'].read_text())
    data['sources'][0]['unique_positions'] = 1
    _write(files['manifest'], data)
    with pytest.raises(ValueError, match='再計算'):
        _resolve(_argv(files))


def test_duplicate_json_key_manifest_is_rejected(files):
    text = files['manifest'].read_text()
    files['manifest'].write_text(
        '{"schema_version": 1, ' + text[1:], encoding='utf-8')
    with pytest.raises(ValueError, match='重複'):
        _resolve(_argv(files))


@pytest.mark.parametrize('module', [cv, collect_vla5])
def test_collection_cli_stops_before_output_on_bad_manifest(
        files, tmp_path, module):
    out = tmp_path / 'staging'
    with pytest.raises(ValueError, match='指紋'):
        module.main(['--model', 'unused.zip', '--out', str(out),
                     *_argv(files, sha256='0' * 64)])
    assert not out.exists()


@pytest.mark.parametrize('argv', [
    ['--exclusion-manifest', ''],
    ['--exclusion-manifest-sha256', ''],
])
def test_empty_manifest_arguments_are_not_treated_as_absent(files, argv):
    with pytest.raises(ValueError, match='すべて明示'):
        _resolve(argv)
    with pytest.raises(ValueError, match='併用できません'):
        _resolve(['--exclude', str(files['tasks']), *argv])


def test_moved_source_with_equals_in_name_uses_explicit_path(files):
    moved = files['tasks'].rename(files['tasks'].with_name('moved=1.json'))
    positions, provenance = _resolve(_argv(files, sources=[
        f"甲={moved}", f"乙={files['episodes']}"]))
    assert len(positions) == 3
    assert provenance['sources']['甲']['path'] == str(moved)
