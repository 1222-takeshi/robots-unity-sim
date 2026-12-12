"""合成した run と比較結果を使い、ROS なしで索引を検証する。"""
import json

import pytest

from index_runs import build_index, main


def write_json(path, data):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(data), encoding='utf-8')


@pytest.fixture
def meta():
    return {
        'robot': 'diffdrive',
        'run_id': 'run-a',
        'mode': 'replay',
        'started_at': '2026-11-28T06:04:53Z',
        'profile': {'unit': 'default', 'resolved_hash': 'abc'},
        'git': {'sha': 'def', 'dirty': False},
        'seed': 0,
        'clock_source': 'sim',
        'source_run': {'run_id': 'original', 'bag_sha256': '123'},
        'bag': None,
    }


def test_complete_run(tmp_path, meta):
    root = str(tmp_path) + '/'
    write_json(tmp_path / 'eval' / 'run-a' / 'meta.json', meta)
    expected = {key: value for key, value in meta.items() if key != 'bag'}
    expected.update(path='eval/run-a', root=root, quality=None, comparisons=[], missing=[])
    assert build_index([root]) == {
        'format': 'run-index', 'version': 1, 'roots': [root],
        'runs': [expected], 'comparisons': [],
    }


def test_null_profile(tmp_path, meta):
    write_json(tmp_path / 'meta.json', dict(meta, profile=None))
    run, = build_index([str(tmp_path)])['runs']
    assert run['path'] == '.'
    assert run['profile'] is None
    assert run['missing'] == ['profile.unit', 'profile.resolved_hash']


def test_missing_git(tmp_path, meta):
    del meta['git']
    write_json(tmp_path / 'meta.json', meta)
    run, = build_index([str(tmp_path)])['runs']
    assert run['git'] is None
    assert run['missing'] == ['git.sha']


def test_broken_meta(tmp_path):
    directory = tmp_path / 'broken'
    directory.mkdir()
    (directory / 'meta.json').write_text('{', encoding='utf-8')
    run, = build_index([str(tmp_path)])['runs']
    assert run['run_id'] == 'broken'
    assert run['meta_error']
    assert 'source_run' not in run
    assert all(run[field] is None for field in (
        'robot', 'mode', 'started_at', 'profile', 'git', 'seed', 'clock_source',
    ))
    assert run['missing'] == [
        'robot', 'run_id', 'mode', 'started_at', 'git.sha',
        'profile.unit', 'profile.resolved_hash',
    ]


def test_ground_truth(tmp_path, meta):
    ground_truth = {'method': 'apriltag', 'position_error_m': 0.012, 'yaw_error_deg': None}
    write_json(tmp_path / 'meta.json', dict(meta, ground_truth=ground_truth))
    run, = build_index([str(tmp_path)])['runs']
    assert run['ground_truth'] == ground_truth
    # 拡張キーは必須キーに含めない（付けない記録もそのまま読める）
    assert run['missing'] == []


@pytest.mark.parametrize('unit_profile', [
    None,
    {'model': 'esp32cam', 'unit': 'example-01', 'resolved_hash': '73f38f6b6c42'},
])
def test_camera(tmp_path, meta, unit_profile):
    camera = {
        'frame_id': 'camera_frame', 'base_frame': 'base_link',
        'image_topic': '/camera/image_raw', 'info_topic': '/camera/camera_info',
        'bag_path': 'bag_camera', 'truth_pose_topic': '/sim/truth',
        'unit_profile': unit_profile,
    }
    write_json(tmp_path / 'meta.json', dict(meta, camera=camera))
    run, = build_index([str(tmp_path)])['runs']
    assert run['camera'] == camera
    assert run['missing'] == []


def test_null_camera(tmp_path, meta):
    write_json(tmp_path / 'meta.json', dict(meta, camera=None))
    run, = build_index([str(tmp_path)])['runs']
    assert run['camera'] is None
    assert run['missing'] == []


def test_without_camera(tmp_path, meta):
    write_json(tmp_path / 'meta.json', meta)
    run, = build_index([str(tmp_path)])['runs']
    assert 'camera' not in run
    assert run['missing'] == []


def test_quality(tmp_path, meta):
    write_json(tmp_path / 'meta.json', meta)
    write_json(tmp_path / 'quality_extra.json', {'samples': 10})
    write_json(tmp_path / 'quality.json', {'samples': 42})
    run, = build_index([str(tmp_path)])['runs']
    assert run['quality'] == {'file': 'quality.json', 'data': {'samples': 42}}
    (tmp_path / 'quality.json').write_text('{', encoding='utf-8')
    run, = build_index([str(tmp_path)])['runs']
    assert run['quality'] == {'file': 'quality.json', 'data': None}
    assert run['quality_error']


def test_comparison_links_and_scan_boundaries(tmp_path, meta):
    first_root = tmp_path / 'first'
    second_root = tmp_path / 'second'
    first_run = first_root / 'run-a'
    write_json(first_run / 'meta.json', meta)
    write_json(first_run / 'bag' / 'meta.json', {})
    write_json(second_root / 'run-b' / 'meta.json', dict(meta, run_id='run-b'))
    comparison = second_root / 'compare' / 'fallback-a__run-b'
    write_json(comparison / 'compare.json', {
        'run_a': {'run_id': 'run-a'},
        'stamp_axis': {'comparable': False},
        'odom': {'final_position_deviation_m': 0.12, 'final_yaw_deviation_rad': 0.0},
    })
    write_json(comparison / 'nested' / 'compare.json', {})
    (first_root / 'linked').symlink_to(second_root, target_is_directory=True)
    (first_run / 'quality.json').symlink_to(comparison / 'compare.json')
    index = build_index([str(second_root), str(first_root)])
    reference = {'run_a': 'run-a', 'run_b': 'run-b', 'path': 'compare/fallback-a__run-b'}
    assert index['comparisons'] == [dict(
        reference, root=str(second_root), comparable=False,
        final_position_deviation_m=0.12, final_yaw_deviation_rad=0.0,
    )]
    assert [run['run_id'] for run in index['runs']] == ['run-a', 'run-b']
    assert [run['comparisons'] for run in index['runs']] == [[reference], [reference]]
    assert index['runs'][0]['quality'] is None


def test_cli_output_and_determinism(tmp_path, meta, capsys):
    write_json(tmp_path / 'missing-date' / 'meta.json', {})
    write_json(tmp_path / 'dated' / 'meta.json', dict(meta, robot='二輪'))
    root = str(tmp_path)
    output = tmp_path / 'index.json'
    assert main([root, '--out', str(output)]) == 0
    first = output.read_bytes()
    assert main([root, '--out', str(output)]) == 0
    assert output.read_bytes() == first
    assert capsys.readouterr().out == ''
    assert main([root]) == 0
    assert capsys.readouterr().out.encode('utf-8') == first
    assert first.endswith(b'\n')
    assert '二輪'.encode('utf-8') in first
    assert [run['run_id'] for run in json.loads(first)['runs']] == ['run-a', 'missing-date']


def test_cli_missing_root(tmp_path):
    with pytest.raises(SystemExit) as exc:
        main([str(tmp_path), str(tmp_path / 'missing')])
    assert exc.value.code == 2
