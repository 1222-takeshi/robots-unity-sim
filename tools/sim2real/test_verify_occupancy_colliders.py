"""占有グリッドの生成器とコライダー検証器を CLI から確かめる。"""
import hashlib
import json
from pathlib import Path
import subprocess
import sys

import numpy as np
import pytest


TOOLS = Path(__file__).resolve().parent
GENERATOR = TOOLS / 'occupancy_to_boxes.py'
VERIFIER = TOOLS / 'verify_occupancy_colliders.py'


def run_tool(tool, *args):
    """現在の Python で CLI を実行する。"""
    return subprocess.run([sys.executable, '-B', str(tool), *map(str, args)],
                          capture_output=True, encoding='utf-8')


def write_run(tmp_path, dimensions, occupied):
    """原点からずれたグリッド定義と小さな占有配列を作る。"""
    run_dir = tmp_path / 'run'
    run_dir.mkdir()
    voxel = 0.2
    lower = [-0.5, 1.0, 2.0]
    grid = {
        'origin': [0, 0, 0],
        'axes': {'axis_u': [1, 0, 0], 'up_axis': [0, 1, 0], 'axis_v': [0, 0, 1]},
        'axis_order': ['u', 'h', 'v'],
        'bounds': {axis: [start, start + n * voxel]
                   for axis, start, n in zip('uhv', lower, dimensions)},
        'voxel_size': voxel,
        'dimensions': dimensions,
        'first_voxel_center': [start + voxel / 2 for start in lower],
    }
    (run_dir / 'meta.json').write_text(json.dumps({'run_id': 'test', 'grid': grid}),
                                      encoding='utf-8')
    occupancy = np.zeros(dimensions, dtype=np.uint8)
    for index in occupied:
        occupancy[index] = 1
    np.save(run_dir / 'occupancy.npy', occupancy)
    return run_dir


def generate(run_dir, output, block):
    """箱を生成し、出力ファイルを読み込む。"""
    proc = run_tool(GENERATOR, run_dir, '--block', block, '--out', output)
    assert proc.returncode == 0, proc.stderr
    return json.loads(output.read_text(encoding='utf-8'))


@pytest.mark.parametrize('dimensions,occupied,block,extents,added', [
    ((3, 3, 3), [(1, 1, 1)], 1, [(1, 1, 1)], 0),
    ((3, 3, 3), [(1, 1, 1)], 3, [(3, 3, 3)], 26),
    ((2, 4, 2), [(0, 0, 0), (0, 2, 0)], 1, [(1, 1, 1), (1, 1, 1)], 0),
    ((3, 3, 3), [], 1, [], 0),
    ((4, 5, 7), [(3, 4, 6)], 3, [(1, 2, 1)], 1),
], ids=['single', 'pooled', 'separate-runs', 'empty', 'clipped'])
def test_coverage(tmp_path, dimensions, occupied, block, extents, added):
    run_dir = write_run(tmp_path, dimensions, occupied)
    output = tmp_path / 'boxes.json'
    result = generate(run_dir, output, block)
    assert len(result['boxes']) == len(extents)
    for box, extent in zip(result['boxes'], extents):
        assert box['size'] == pytest.approx(np.array(extent) * result['grid']['voxel_size'])

    proc = run_tool(VERIFIER, run_dir, output)
    assert proc.returncode == 0, proc.stdout + proc.stderr
    assert f'元の占有にない被覆 {added}（参考）' in proc.stdout


def test_deterministic_boxes(tmp_path):
    run_dir = write_run(tmp_path, (4, 4, 3),
                        [(0, 0, 0), (1, 0, 0), (0, 2, 0), (2, 1, 2)])
    first = generate(run_dir, tmp_path / 'first.json', 1)
    second = generate(run_dir, tmp_path / 'second.json', 1)
    assert first['boxes'] == second['boxes']


@pytest.mark.parametrize('change,diagnostic', [
    ('shrink', '被覆: 不合格（不足 9、過剰 0'),
    ('outside', '範囲: 不合格'),
    ('stats', '統計の照合: 不合格（occupied_voxels_raw）'),
])
def test_detects_changes(tmp_path, change, diagnostic):
    run_dir = write_run(tmp_path, (3, 3, 3), [(1, 1, 1)])
    output = tmp_path / 'boxes.json'
    result = generate(run_dir, output, 3)
    voxel = result['grid']['voxel_size']
    box = result['boxes'][0]

    if change == 'shrink':
        # 下端を保ったまま u 方向に 1 ボクセル縮める。
        box['size'][0] -= voxel
        box['center'][0] -= voxel / 2
    elif change == 'outside':
        box['center'][0] -= voxel
    else:
        result['stats']['occupied_voxels_raw'] += 1
    output.write_text(json.dumps(result), encoding='utf-8')

    proc = run_tool(VERIFIER, run_dir, output)
    assert proc.returncode == 1, proc.stdout + proc.stderr
    assert diagnostic in proc.stdout
    assert '再生成との照合: 不合格' in proc.stdout
    if change == 'outside':
        assert '被覆: 不合格（不足 9、過剰 9' in proc.stdout


@pytest.mark.parametrize('alter_stats', [False, True], ids=['passed', 'failed-stats'])
def test_json_verification(tmp_path, alter_stats):
    run_dir = write_run(tmp_path, (3, 3, 3), [(1, 1, 1)])
    boxes_path = tmp_path / 'boxes.json'
    result = generate(run_dir, boxes_path, 3)
    expected_stats = result['stats'].copy()
    if alter_stats:
        result['stats']['occupied_voxels_raw'] += 1
        boxes_path.write_text(json.dumps(result), encoding='utf-8')

    output = tmp_path / 'reports' / 'verification.json'
    baseline = run_tool(VERIFIER, run_dir, boxes_path)
    proc = run_tool(VERIFIER, run_dir, boxes_path, '--json-out', output)
    assert proc.returncode == baseline.returncode == int(alter_stats)
    assert proc.stdout == baseline.stdout

    content = output.read_text(encoding='utf-8')
    assert content.endswith('\n')
    verification = json.loads(content)
    assert verification['kind'] == 'occupancy_boxes_verification'
    assert verification['parameters'] == result['parameters']
    assert verification['source'] == {
        'run_id': 'test',
        'grid_file': 'occupancy.npy',
        'hashes': {
            'grid': hashlib.sha256((run_dir / 'occupancy.npy').read_bytes()).hexdigest(),
            'meta': hashlib.sha256((run_dir / 'meta.json').read_bytes()).hexdigest(),
            'boxes': hashlib.sha256(boxes_path.read_bytes()).hexdigest(),
        },
    }
    assert verification['passed'] is (not alter_stats)
    checks = verification['checks']
    assert {key: value['passed'] for key, value in checks.items()} == {
        'coverage': True, 'range': True, 'stats': not alter_stats,
        'sha256': True, 'regeneration': not alter_stats,
    }
    assert checks['coverage']['missing'] == checks['coverage']['extra'] == 0
    assert checks['coverage']['added'] == 26
    assert checks['stats']['stats']['occupied_voxels_raw'] == expected_stats['occupied_voxels_raw']
    if alter_stats:
        assert checks['stats']['mismatches'] == ['occupied_voxels_raw']


def test_json_verification_input_error(tmp_path):
    run_dir = write_run(tmp_path, (1, 1, 1), [])
    boxes_path = tmp_path / 'boxes.json'
    generate(run_dir, boxes_path, 1)
    (run_dir / 'occupancy.npy').unlink()

    output = tmp_path / 'verification.json'
    baseline = run_tool(VERIFIER, run_dir, boxes_path)
    proc = run_tool(VERIFIER, run_dir, boxes_path, '--json-out', output)
    assert proc.returncode == baseline.returncode == 1
    assert proc.stdout == baseline.stdout
    verification = json.loads(output.read_text(encoding='utf-8'))
    assert verification['passed'] is False
    check = verification['checks']['input']
    assert check['passed'] is False
    assert 'occupancy.npy' in check['detail']


def test_json_verification_existing_output(tmp_path):
    run_dir = write_run(tmp_path, (1, 1, 1), [])
    boxes_path = tmp_path / 'boxes.json'
    generate(run_dir, boxes_path, 1)
    output = tmp_path / 'verification.json'
    output.write_text('existing', encoding='utf-8')

    proc = run_tool(VERIFIER, run_dir, boxes_path, '--json-out', output)
    assert proc.returncode == 1
    assert '出力先が既にあります' in proc.stdout
    assert output.read_text(encoding='utf-8') == 'existing'
