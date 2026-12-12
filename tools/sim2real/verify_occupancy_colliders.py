#!/usr/bin/env python3
"""占有グリッドと生成されたコライダー箱の被覆・範囲・統計を検証する。"""
import argparse
import hashlib
import io
import json
from pathlib import Path
import subprocess
import sys
import tempfile

import numpy as np

from occupancy_to_boxes import binarize, check_grid, merge_boxes


REPO = Path(__file__).resolve().parents[2]
GENERATOR = Path(__file__).resolve().with_name('occupancy_to_boxes.py')
INDEX_TOLERANCE = 1e-6


def expected_coverage(occupancy, block):
    """端数を含む各区画を縮約し、元のグリッドの形まで展開する。"""
    pooled = occupancy
    for axis, length in enumerate(occupancy.shape):
        starts = np.arange(0, length, min(block, length))
        pooled = np.logical_or.reduceat(pooled, starts, axis=axis)
    expected = pooled
    for axis, length in enumerate(occupancy.shape):
        indices = np.arange(length) // min(block, length)
        expected = np.take(expected, indices, axis=axis)
    return pooled, expected


def box_bounds(box, grid):
    """箱の中心と大きさを元のグリッドの半開区間へ戻す。"""
    center = np.asarray(box['center'], dtype=float)
    size = np.asarray(box['size'], dtype=float)
    if (center.shape != (3,) or size.shape != (3,)
            or not np.isfinite(center).all() or not np.isfinite(size).all()
            or np.any(size <= 0)):
        raise ValueError('中心または大きさが不正です')

    with np.errstate(over='ignore', invalid='ignore'):
        midpoint = (center - grid['first_voxel_center']) / grid['voxel_size']
        half_span = (size / grid['voxel_size'] - 1) / 2
        edges = np.array([midpoint - half_span, midpoint + half_span])
        rounded = np.rint(edges)
        if (not np.isfinite(edges).all()
                or np.any(np.abs(edges - rounded) > INDEX_TOLERANCE)):
            raise ValueError('箱の端がボクセル境界と一致しません')

    lower, upper = rounded
    if np.any(lower > upper) or np.any(size / grid['voxel_size'] < 1 - INDEX_TOLERANCE):
        raise ValueError('箱の大きさが 1 ボクセル未満です')
    return tuple((int(lo), int(hi) + 1) for lo, hi in zip(lower, upper))


def union_volume(regions):
    """箱の端で各軸を区切り、重複を除いたボクセル数を求める。"""
    if not regions:
        return 0
    if not regions[0]:
        return 1
    edges = sorted({edge for region in regions for edge in region[0]})
    return sum(
        (stop - start) * union_volume(
            [region[1:] for region in regions if region[0][0] <= start < region[0][1]]
        )
        for start, stop in zip(edges, edges[1:])
    )


def report(label, passed, detail):
    """項目の合否と詳細を表示する。"""
    judgment = '合格' if passed else '不合格'
    print(f'{label}: {judgment}（{detail}）')
    return passed


def same_json(left, right):
    """キー順を無視し、数値や真偽値の型も含めて比較する。"""
    return json.dumps(left, sort_keys=True) == json.dumps(right, sort_keys=True)


def verify(run_dir, result, verification=None):
    """入力から被覆と統計を再計算し、生成器の再実行結果も照合する。"""
    if verification is None:
        verification = new_verification()
    checks = verification['checks']

    def check(key, label, passed, detail, **details):
        checks[key] = {'passed': passed, 'detail': detail, **details}
        return report(label, passed, detail)

    params = result['parameters']
    block, tau = params['block'], params['tau']
    grid_file, radius = params['grid_file'], params['probe_radius']
    if (type(block) is not int or block < 1 or not 0 <= tau <= 1
            or not np.isfinite(radius) or radius <= 0
            or not grid_file or Path(grid_file).name != grid_file):
        raise ValueError('parameters の値が不正です')

    verification['parameters'].update(block=block, tau=tau, probe_radius=radius,
                                      grid_file=grid_file)
    source = verification['source']
    source['grid_file'] = grid_file
    hashes = source['hashes']
    meta_bytes = (run_dir / 'meta.json').read_bytes()
    hashes['meta'] = hashlib.sha256(meta_bytes).hexdigest()
    meta = json.loads(meta_bytes)
    run_id = meta.get('run_id') if isinstance(meta, dict) else None
    if isinstance(run_id, (str, int)):
        source['run_id'] = run_id
    grid = check_grid(meta['grid'])
    grid_bytes = (run_dir / grid_file).read_bytes()
    hashes['grid'] = hashlib.sha256(grid_bytes).hexdigest()
    values = np.load(io.BytesIO(grid_bytes), allow_pickle=False)
    raw = binarize(values, grid['dimensions'], tau)
    pooled, expected = expected_coverage(raw, block)

    boxes = result['boxes']
    if not isinstance(boxes, list):
        raise ValueError('boxes は配列である必要があります')
    actual = np.zeros_like(raw)
    range_errors = []
    exterior = []
    clipped_exterior = []
    for index, box in enumerate(boxes):
        try:
            bounds = box_bounds(box, grid)
        except (KeyError, TypeError, ValueError, OverflowError) as exc:
            range_errors.append(f'箱 {index}: {exc}')
            continue
        clipped = tuple((max(0, lo), min(n, hi)) for (lo, hi), n in zip(bounds, raw.shape))
        intersects = all(lo < hi for lo, hi in clipped)
        if bounds != clipped:
            range_errors.append(f'箱 {index}: グリッド範囲外です')
            exterior.append(bounds)
            if intersects:
                clipped_exterior.append(clipped)
        if intersects:
            actual[tuple(slice(lo, hi) for lo, hi in clipped)] = True

    outside = union_volume(exterior) - union_volume(clipped_exterior)
    missing = int(np.count_nonzero(expected & ~actual))
    extra = int(np.count_nonzero(actual & ~expected)) + outside
    added = int(np.count_nonzero(actual & ~raw)) + outside
    check('coverage', '被覆', not (missing or extra or range_errors),
          f'不足 {missing}、過剰 {extra}、'
          f'元の占有にない被覆 {added}（参考）'
          + ('、範囲検査で不正な箱あり' if range_errors else ''),
          missing=missing, extra=extra, added=added)
    check('range', '範囲', not range_errors, ' / '.join(range_errors) or f'箱 {len(boxes)} 個',
          errors=range_errors)

    merged, run_count = merge_boxes(pooled)
    expected_stats = {
        'occupied_voxels_raw': int(np.count_nonzero(raw)),
        'occupied_voxels': int(np.count_nonzero(pooled)),
        'column_runs': run_count,
        'boxes': len(merged),
    }
    stat_errors = [key for key, value in expected_stats.items()
                   if not same_json(result['stats'].get(key), value)]
    check('stats', '統計の照合', not stat_errors,
          ', '.join(stat_errors) or str(expected_stats), stats=expected_stats,
          mismatches=stat_errors)

    hash_errors = [key for key in ('meta', 'grid')
                   if result['source']['hashes'].get(key) != hashes[key]]
    check('sha256', 'SHA-256 の照合', not hash_errors,
          ', '.join(hash_errors) or 'meta.json とグリッドが一致', mismatches=hash_errors)

    with tempfile.TemporaryDirectory(prefix='.verify-colliders-', dir=REPO) as temp_dir:
        output = Path(temp_dir) / 'boxes.json'
        proc = subprocess.run(
            [sys.executable, '-B', str(GENERATOR), str(run_dir),
             f'--grid-file={grid_file}', f'--block={block}', f'--tau={tau}',
             f'--probe-radius={radius}', '--out', str(output)],
            capture_output=True, encoding='utf-8',
        )
        if proc.returncode:
            return check('regeneration', '再生成との照合', False,
                         proc.stderr.strip() or f'終了コード {proc.returncode}')
        regenerated = json.loads(output.read_text(encoding='utf-8'))

    fields = ('boxes', 'stats', 'probe_target', 'parameters', 'source', 'grid', 'kind')
    differences = [key for key in fields
                   if key not in result or not same_json(result[key], regenerated[key])]
    check('regeneration', '再生成との照合', not differences,
          ', '.join(differences) or '全照合項目が一致', mismatches=differences)
    return all(check['passed'] for check in checks.values())


def new_verification():
    return {
        'kind': 'occupancy_boxes_verification',
        'source': {'run_id': None, 'grid_file': None,
                   'hashes': dict.fromkeys(('grid', 'meta', 'boxes'))},
        'parameters': dict.fromkeys(('block', 'tau', 'probe_radius', 'grid_file')),
        'checks': {},
        'passed': False,
        'git': dict.fromkeys(('sha', 'dirty')),
    }


def write_verification(path, verification):
    try:
        sha = subprocess.check_output(['git', 'rev-parse', 'HEAD'], cwd=REPO,
                                      text=True, stderr=subprocess.DEVNULL).strip()
        dirty = bool(subprocess.check_output(['git', 'status', '--porcelain'], cwd=REPO,
                                             stderr=subprocess.DEVNULL))
        verification['git'] = {'sha': sha, 'dirty': dirty}
    except (OSError, subprocess.CalledProcessError):
        pass

    content = json.dumps(verification, indent=2, allow_nan=False) + '\n'
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open('x', encoding='utf-8') as stream:
        stream.write(content)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run_dir', type=Path, help='meta.json とグリッドがあるディレクトリ')
    parser.add_argument('boxes_json', type=Path, help='生成器が出力した JSON')
    parser.add_argument('--json-out', type=Path, help='検証結果の JSON のパス（未作成のもの）')
    args = parser.parse_args()
    verification = new_verification()
    try:
        if args.json_out is not None and args.json_out.exists():
            raise ValueError(f'出力先が既にあります: {args.json_out}')
    except (OSError, ValueError) as exc:
        report('検証', False, str(exc))
        return 1

    try:
        if args.json_out is None:
            result = json.loads(args.boxes_json.read_text(encoding='utf-8'))
        else:
            boxes_bytes = args.boxes_json.read_bytes()
            verification['source']['hashes']['boxes'] = hashlib.sha256(boxes_bytes).hexdigest()
            with io.TextIOWrapper(io.BytesIO(boxes_bytes), encoding='utf-8') as stream:
                result = json.load(stream)
        verification['passed'] = verify(args.run_dir, result, verification)
    except (OSError, EOFError, ValueError, KeyError, TypeError, AttributeError, OverflowError) as exc:
        report('検証', False, str(exc))
        checks = verification['checks']
        stage = 'input'
        if checks:
            stage = next(key for key in ('stats', 'sha256', 'regeneration') if key not in checks)
        checks[stage] = {'passed': False, 'detail': str(exc)}

    if args.json_out is not None:
        try:
            write_verification(args.json_out, verification)
        except (OSError, ValueError) as exc:
            report('検証', False, str(exc))
            return 1
    return 0 if verification['passed'] else 1


if __name__ == '__main__':
    sys.exit(main())
