#!/usr/bin/env python3
"""占有グリッドを統合した直方体（箱）の列に変換して JSON を出す。

numpy が必要。手順と座標系は docs/sim2real/reconstruction_occupancy_collision.md を参照。
"""
import argparse
import hashlib
import io
import json
from pathlib import Path
import subprocess

import numpy as np


AXIS_NAMES = ('axis_u', 'up_axis', 'axis_v')
GRID_KEYS = ('origin', 'axes', 'axis_order', 'bounds', 'voxel_size', 'dimensions',
             'first_voxel_center')


def check_grid(grid):
    """meta.json の grid を検証し、出力に使う項目だけを返す。"""
    grid = {key: grid[key] for key in GRID_KEYS}
    if grid['axis_order'] != ['u', 'h', 'v']:
        raise ValueError('grid.axis_order は [u, h, v] である必要があります')
    for key in ('origin', 'first_voxel_center'):
        values = np.asarray(grid[key], dtype=np.float64)
        if values.shape != (3,) or not np.isfinite(values).all():
            raise ValueError(f'grid.{key} が不正です')
    axes = np.column_stack([grid['axes'][name] for name in AXIS_NAMES]).astype(np.float64)
    if axes.shape != (3, 3) or not np.allclose(axes.T @ axes, np.eye(3), atol=1e-8):
        raise ValueError('grid.axes が正規直交ではありません')
    bounds = np.array([grid['bounds'][name] for name in ('u', 'h', 'v')], dtype=np.float64)
    if (bounds.shape != (3, 2) or not np.isfinite(bounds).all()
            or np.any(bounds[:, 0] >= bounds[:, 1])):
        raise ValueError('grid.bounds が不正です')
    size = float(grid['voxel_size'])
    if not (np.isfinite(size) and size > 0):
        raise ValueError('grid.voxel_size は正の有限値である必要があります')
    dimensions = grid['dimensions']
    if len(dimensions) != 3 or not all(type(n) is int and n > 0 for n in dimensions):
        raise ValueError('grid.dimensions が不正です')
    return grid


def binarize(values, dimensions, tau):
    """float は tau で二値化し、整数・真偽は 0/1 をそのまま占有とする。"""
    if not isinstance(values, np.ndarray) or values.shape != tuple(dimensions):
        raise ValueError(f'グリッドの形が grid.dimensions {dimensions} と一致しません')
    if values.dtype.kind == 'f':
        if not (np.isfinite(values).all() and values.min() >= 0 and values.max() <= 1):
            raise ValueError('float のグリッドは 0〜1 の有限値である必要があります')
        return values >= tau
    if values.dtype.kind not in 'biu':
        raise ValueError(f'対応していないグリッドの型です: {values.dtype}')
    if not ((values == 0) | (values == 1)).all():
        raise ValueError('整数のグリッドは 0 と 1 だけである必要があります')
    return values.astype(bool)


def pool(occupancy, block):
    """各軸の最大値プーリング。端数は 0 で埋めて切り上げる。"""
    shape = [-(-n // block) for n in occupancy.shape]
    padded = np.pad(occupancy, [(0, m * block - n) for m, n in zip(shape, occupancy.shape)])
    return padded.reshape([x for m in shape for x in (m, block)]).max(axis=(1, 3, 5))


def column_runs(column):
    """h 方向の連続区間を (下端, 上端) の組で返す。両端を含む。"""
    edges = np.flatnonzero(np.diff(np.concatenate(([0], column.view(np.int8), [0]))))
    return tuple((int(start), int(stop) - 1) for start, stop in zip(edges[::2], edges[1::2]))


def merge_boxes(occupancy):
    """箱のインデックス範囲 (i0, j0, k0, i1, j1, k1) の列と、ランの総数を返す。"""
    nu, _, nv = occupancy.shape
    run_count = 0
    # (u の下端, u の上端, シグネチャ) ごとに、該当する v を昇順に集める。
    segments = {}
    for k in range(nv):
        signatures = [column_runs(occupancy[i, :, k]) for i in range(nu)]
        run_count += sum(map(len, signatures))
        i0 = 0
        for i1, signature in enumerate(signatures):
            if i1 + 1 < nu and signatures[i1 + 1] == signature:
                continue
            if signature:
                segments.setdefault((i0, i1, signature), []).append(k)
            i0 = i1 + 1

    boxes = []
    for (i0, i1, signature), rows in segments.items():
        k0 = rows[0]
        for index, k1 in enumerate(rows):
            if index + 1 < len(rows) and rows[index + 1] == k1 + 1:
                continue
            boxes.extend((i0, j0, k0, i1, j1, k1) for j0, j1 in signature)
            if index + 1 < len(rows):
                k0 = rows[index + 1]
    return boxes, run_count


def to_original(boxes, block, dimensions):
    """プーリング後の範囲を元のグリッドの範囲に戻し、全順序で並べる。"""
    result = []
    for box in boxes:
        lower = [index * block for index in box[:3]]
        # 0 で埋めた部分は箱に含めない。
        upper = [min((index + 1) * block, n) - 1 for index, n in zip(box[3:], dimensions)]
        result.append((*lower, *upper))
    return sorted(result, key=lambda b: (b[2], b[0], b[1], b[5], b[3], b[4]))


def box_geometry(boxes, grid):
    """グリッド座標の中心と大きさ（どちらも N×3）を返す。"""
    indices = np.asarray(boxes, dtype=np.int64).reshape(-1, 6)
    lower, upper = indices[:, :3], indices[:, 3:]
    size = grid['voxel_size']
    centers = np.asarray(grid['first_voxel_center']) + (lower + upper) / 2 * size
    return centers, (upper - lower + 1) * size


def find_probe_target(boxes, centers, sizes, grid, radius):
    """上面が広く高く中央に近い順に調べ、周囲に高い箱が無い最初の箱を返す。"""
    if not boxes:
        return None
    indices = np.asarray(boxes, dtype=np.int64)
    # 面積と高さは整数で比べ、浮動小数点の誤差で順位が変わらないようにする。
    area = (indices[:, 3] - indices[:, 0] + 1) * (indices[:, 5] - indices[:, 2] + 1)
    top_index = indices[:, 4]
    horizontal = centers[:, [0, 2]]
    half = sizes[:, [0, 2]] / 2
    middle = np.array([np.mean(grid['bounds']['u']), np.mean(grid['bounds']['v'])])
    off_center = np.linalg.norm(horizontal - middle, axis=1)
    # lexsort は最後のキーが最優先。同順位は箱の添字順。
    order = np.lexsort((np.arange(len(boxes)), off_center, -top_index, -area))
    # ちょうど半径の距離は「以内」とする。丸め誤差の分だけ余裕を持たせる。
    limit = radius + grid['voxel_size'] * 1e-6
    for index in order:
        higher = top_index > top_index[index]
        gap = np.maximum(np.abs(horizontal[higher] - horizontal[index]) - half[higher], 0)
        if np.any(np.hypot(gap[:, 0], gap[:, 1]) <= limit):
            continue
        top = float(centers[index, 1] + sizes[index, 1] / 2)
        return {
            'box_index': int(index),
            'top_center': [float(centers[index, 0]), top, float(centers[index, 2])],
            'top': top,
        }
    return None


def main():
    parser = argparse.ArgumentParser(description='占有グリッドを直方体の列に変換する')
    parser.add_argument('run_dir', type=Path, help='meta.json とグリッドがあるディレクトリ')
    parser.add_argument('--grid-file', default='occupancy.npy', help='run_dir 内のグリッドファイル名')
    parser.add_argument('--tau', type=float, default=0.5, help='float グリッドの二値化の閾値')
    parser.add_argument('--block', type=int, default=1, help='最大値プーリングの倍率')
    parser.add_argument('--probe-radius', type=float, default=0.5,
                        help='プローブ球の半径（グリッドの長さ単位）')
    parser.add_argument('--out', type=Path, required=True, help='出力 JSON のパス（未作成のもの）')
    args = parser.parse_args()
    if not (0 <= args.tau <= 1 and args.block >= 1
            and np.isfinite(args.probe_radius) and args.probe_radius > 0):
        parser.error('tau は 0〜1、block は 1 以上の整数、probe-radius は正の有限値で指定してください')
    if Path(args.grid_file).name != args.grid_file:
        parser.error('grid-file は run_dir 内のファイル名で指定してください')

    try:
        if args.out.exists():
            raise ValueError(f'出力先が既にあります: {args.out}')
        meta_bytes = (args.run_dir / 'meta.json').read_bytes()
        meta = json.loads(meta_bytes)
        run_id = meta['run_id']
        grid = check_grid(meta['grid'])
        grid_bytes = (args.run_dir / args.grid_file).read_bytes()
        values = np.load(io.BytesIO(grid_bytes), allow_pickle=False)
        occupancy = binarize(values, grid['dimensions'], args.tau)
        repo = Path(__file__).resolve().parents[2]
        sha = subprocess.check_output(['git', 'rev-parse', 'HEAD'], cwd=repo, text=True).strip()
        dirty = bool(subprocess.check_output(['git', 'status', '--porcelain'], cwd=repo))

        pooled = pool(occupancy, args.block)
        merged, run_count = merge_boxes(pooled)
        boxes = to_original(merged, args.block, grid['dimensions'])
        centers, sizes = box_geometry(boxes, grid)
        target = find_probe_target(boxes, centers, sizes, grid, args.probe_radius)
        result = {
            'kind': 'occupancy_boxes',
            'source': {
                'run_id': run_id,
                'grid_file': args.grid_file,
                'hashes': {
                    'grid': hashlib.sha256(grid_bytes).hexdigest(),
                    'meta': hashlib.sha256(meta_bytes).hexdigest(),
                },
            },
            'parameters': {
                'block': args.block, 'tau': args.tau,
                'probe_radius': args.probe_radius, 'grid_file': args.grid_file,
            },
            'grid': grid,
            'stats': {
                'occupied_voxels_raw': int(occupancy.sum()),
                'occupied_voxels': int(pooled.sum()),
                'column_runs': run_count,
                'boxes': len(boxes),
                'probe_target_found': target is not None,
            },
            'boxes': [{'center': c, 'size': s} for c, s in zip(centers.tolist(), sizes.tolist())],
            'probe_target': target,
            'git': {'sha': sha, 'dirty': dirty},
        }
        text = json.dumps(result, indent=2, allow_nan=False) + '\n'
        args.out.parent.mkdir(parents=True, exist_ok=True)
        with args.out.open('x', encoding='utf-8') as stream:
            stream.write(text)
    except (OSError, EOFError, ValueError, KeyError, TypeError,
            subprocess.CalledProcessError) as exc:
        parser.exit(1, f'occupancy_to_boxes: {exc}\n')

    print(args.out)
    stats = result['stats']
    print(f"占有ボクセル {stats['occupied_voxels_raw']}（プーリング後 {stats['occupied_voxels']}）、"
          f"列ラン {stats['column_runs']}、箱 {stats['boxes']}")
    print(f'プローブ対象: {json.dumps(target) if target else "なし"}')


if __name__ == '__main__':
    main()
