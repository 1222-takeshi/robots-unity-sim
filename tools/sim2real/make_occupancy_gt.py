#!/usr/bin/env python3
"""3DGS の PLY と上向き推定 JSON から占有グリッドと確認用 PNG を出す。

numpy・Pillow・plyfile が必要。手順と座標系は docs/sim2real/occupancy_gt.md を参照。
"""
import argparse
from datetime import datetime, timezone
import hashlib
import json
from pathlib import Path
import subprocess
from time import perf_counter

import numpy as np
from PIL import Image, ImageDraw
from plyfile import PlyData


AXIS_NAMES = ('axis_u', 'up_axis', 'axis_v')


def columns(vertices, names):
    return np.column_stack([vertices[name] for name in names]).astype(np.float64)


def read_frame(data):
    origin = np.asarray(data['ground_center'], dtype=np.float64)
    axes = np.column_stack([data[name] for name in AXIS_NAMES])
    if (origin.shape != (3,) or not np.isfinite(origin).all()
            or axes.shape != (3, 3) or not np.allclose(axes.T @ axes, np.eye(3), atol=1e-8)):
        raise ValueError('上向き推定 JSON の原点または軸が不正です')
    return origin, axes


def rotation_matrices(quaternions):
    norms = np.linalg.norm(quaternions, axis=1)
    if not np.isfinite(norms).all() or np.any(norms == 0):
        raise ValueError('正規化できない回転があります')
    w, x, y, z = (quaternions / norms[:, None]).T
    return np.stack([
        1 - 2 * (y*y + z*z), 2 * (x*y - z*w), 2 * (x*z + y*w),
        2 * (x*y + z*w), 1 - 2 * (x*x + z*z), 2 * (y*z - x*w),
        2 * (x*z - y*w), 2 * (y*z + x*w), 1 - 2 * (x*x + y*y),
    ], axis=1).reshape(-1, 3, 3)


def make_grid(vertices, frame, size, support):
    origin, axes = read_frame(frame)
    centers = (columns(vertices, ('x', 'y', 'z')) - origin) @ axes
    if not len(centers) or not np.isfinite(centers).all():
        raise ValueError('ガウシアン中心が空、または有限でない値を含みます')
    bounds = np.array([frame['range_u'], np.percentile(centers[:, 1], [1, 99]),
                       frame['range_v']], dtype=np.float64)
    lower, upper = bounds.T
    span = upper - lower
    if not np.isfinite(span).all() or np.any(span <= 0):
        raise ValueError(f'グリッド範囲が退化しています: {bounds.tolist()}')

    dimensions = np.ceil(span / size).astype(np.intp)
    # 端数は両端に分け、固定サイズのまま全ボクセルの中心を範囲内に置く。
    edge = lower - (dimensions * size - span) / 2
    first_center = edge + size / 2
    coordinates = [first + size * np.arange(n) for first, n in zip(first_center, dimensions)]

    inside = ((centers >= lower) & (centers <= upper)).all(axis=1)
    centers = centers[inside]
    selected = vertices[inside]
    rot = axes.T @ rotation_matrices(columns(selected, [f'rot_{i}' for i in range(4)]))
    log_scales = columns(selected, [f'scale_{i}' for i in range(3)])
    logits = selected['opacity'].astype(np.float64)
    if not np.isfinite(log_scales).all() or not np.isfinite(logits).all():
        raise ValueError('スケールまたは不透明度に有限でない値があります')
    variance = np.exp(2 * log_scales) + size**2 / 12
    if not np.isfinite(variance).all():
        raise ValueError('共分散に有限でない値があります')
    alpha = np.exp(-np.logaddexp(0, -logits))

    # 楕円体を軸平行の箱で囲み、その箱の中だけで距離を計算する。
    radii = support * np.sqrt(np.sum(rot**2 * variance[:, None, :], axis=2))
    starts = np.column_stack([
        np.searchsorted(coord, lo, side='left')
        for coord, lo in zip(coordinates, (centers - radii).T)
    ])
    stops = np.column_stack([
        np.searchsorted(coord, hi, side='right')
        for coord, hi in zip(coordinates, (centers + radii).T)
    ])
    # 主軸に戻して標準偏差で割れば、二乗和がマハラノビス距離の二乗になる。
    transform = rot / np.sqrt(variance[:, None, :])
    density = np.zeros(dimensions, dtype=np.float32)
    for center, matrix, opacity, start, stop in zip(centers, transform, alpha, starts, stops):
        if np.any(start == stop):
            continue
        region = tuple(slice(lo, hi) for lo, hi in zip(start, stop))
        u, h, v = (coord[section] - value for coord, section, value
                   in zip(coordinates, region, center))
        distance_sq = (
            u[:, None, None] * matrix[0, 0] + h[None, :, None] * matrix[1, 0]
            + v[None, None, :] * matrix[2, 0]
        )**2
        for a, b, c in matrix.T[1:]:
            distance_sq += (u[:, None, None]*a + h[None, :, None]*b + v[None, None, :]*c)**2
        contribution = np.exp(-0.5 * distance_sq) * opacity
        contribution[distance_sq > support**2] = 0
        # PLY の順に、寄与を float32 にそろえてから足す。
        density[region] += contribution.astype(np.float32)
    np.minimum(density, 1, out=density)
    grid = {
        'origin': origin.tolist(),
        'axes': {name: frame[name] for name in AXIS_NAMES},
        'axis_order': ['u', 'h', 'v'],
        'bounds': dict(zip(('u', 'h', 'v'), bounds.tolist())),
        'voxel_size': size,
        'dimensions': dimensions.tolist(),
        'first_voxel_center': first_center.tolist(),
        'height_percentiles': [1, 99],
    }
    return density, grid, len(selected)


def save_panels(path, panels):
    width, height = panels[0][1].shape
    gap, header = 8, 24
    slot = max(width, 120)
    image = Image.new('L', (len(panels) * (slot + gap) - gap, height + header))
    draw = ImageDraw.Draw(image)
    for i, (label, values) in enumerate(panels):
        x = i * (slot + gap)
        draw.text((x, 4), label, fill=255)
        pixels = np.rint(values.T[::-1] * 255).astype(np.uint8)
        image.paste(Image.fromarray(pixels), (x, header))
    image.save(path)


def sha256(path):
    digest = hashlib.sha256()
    with path.open('rb') as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b''):
            digest.update(block)
    return digest.hexdigest()


def main():
    started = datetime.now(timezone.utc)
    start = perf_counter()
    parser = argparse.ArgumentParser(description='3DGS から占有グリッドを生成する')
    parser.add_argument('ply_path', type=Path)
    parser.add_argument('up_axis_json', type=Path)
    parser.add_argument('--out-dir', required=True, help='出力先。{run_id} は UTC の run ID に置換')
    parser.add_argument('--voxel-size', type=float, default=0.1)
    parser.add_argument('--tau', type=float, default=0.5)
    parser.add_argument('--support-sigma', type=float, default=3.0)
    args = parser.parse_args()
    if not (np.isfinite([args.voxel_size, args.support_sigma]).all()
            and args.voxel_size > 0 and args.support_sigma > 0 and 0 <= args.tau <= 1):
        parser.error('voxel-size と support-sigma は正の有限値、tau は 0〜1 で指定してください')

    run_id = started.strftime('%Y%m%dT%H%M%SZ_occupancy_gt')
    out = Path(args.out_dir.replace('{run_id}', run_id))
    try:
        if out.exists():
            raise ValueError(f'出力先が既にあります: {out}')
        frame_bytes = args.up_axis_json.read_bytes()
        frame = json.loads(frame_bytes)
        if frame['extent_percentile'] != 1:
            raise ValueError('extent_percentile=1 の上向き推定 JSON を指定してください')
        repo = Path(__file__).resolve().parents[2]
        sha = subprocess.check_output(['git', 'rev-parse', 'HEAD'], cwd=repo, text=True).strip()
        dirty = bool(subprocess.check_output(['git', 'status', '--porcelain'], cwd=repo))
        hashes = {'ply': sha256(args.ply_path), 'up_axis_json': hashlib.sha256(frame_bytes).hexdigest()}
        vertices = PlyData.read(args.ply_path)['vertex'].data
        density, grid, in_extent = make_grid(vertices, frame, args.voxel_size, args.support_sigma)
        occupancy = (density >= args.tau).astype(np.uint8)
        occupied = int(occupancy.sum())
        meta = {
            'kind': 'occupancy_gt',
            'run_id': run_id,
            'started_at': started.isoformat(timespec='seconds').replace('+00:00', 'Z'),
            'git': {'sha': sha, 'dirty': dirty},
            'seed': None,
            'hashes': hashes,
            'parameters': {
                'voxel_size': args.voxel_size, 'tau': args.tau, 'support_sigma': args.support_sigma,
                'ground_percentile': frame['ground_percentile'],
                'extent_percentile': frame['extent_percentile'],
            },
            'grid': grid,
            'stats': {
                'voxel_count': occupancy.size, 'occupied_count': occupied,
                'occupancy_ratio': occupied / occupancy.size, 'density_max': float(density.max()),
                'gaussian_count': len(vertices), 'gaussians_in_extent': in_extent,
            },
        }
        out.mkdir(parents=True)
        np.save(out / 'density.npy', density)
        np.save(out / 'occupancy.npy', occupancy)
        (out / 'up_axis.json').write_bytes(frame_bytes)
        save_panels(out / 'bev.png', [
            ('Occupancy BEV', occupancy.max(axis=1)), ('Density BEV', density.max(axis=1)),
        ])
        lo, hi = grid['bounds']['h']
        first_h = grid['first_voxel_center'][1]
        panels = []
        for percent in (25, 50, 75):
            height = lo + (hi - lo) * percent / 100
            index = round((height - first_h) / args.voxel_size)
            index = min(max(index, 0), occupancy.shape[1] - 1)
            panels.append((f'h {percent}%', occupancy[:, index, :]))
        save_panels(out / 'slices.png', panels)
        meta['elapsed_seconds'] = perf_counter() - start
        (out / 'meta.json').write_text(json.dumps(meta, indent=2) + '\n', encoding='utf-8')
    except (OSError, ValueError, KeyError, subprocess.CalledProcessError) as exc:
        parser.exit(1, f'make_occupancy_gt: {exc}\n')
    print(out)


if __name__ == '__main__':
    main()
