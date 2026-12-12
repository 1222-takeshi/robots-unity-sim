#!/usr/bin/env python3
"""ラウンド2 試行2：可視性マスク付き特徴抽出（許容幅の緩和）。

試行1（R2-1）のコードの複製で、変更は可視性許容幅の絶対項だけ：
可視の条件は z <= zb * 1.02 + 10.0（で固定。根拠は試行1の
実測：正解中心の最も有利な視点でのセル最小 z との差の中央値が最大 9.91）。
各視点について COLMAP 疎点群（sparse_pc.ply）の粗い z バッファで可視性を判定し、
可視な視点からだけ RGB 平均・標準偏差・視点数を集計する。正解生成元の 3DGS
ガウシアン中心は使わない。z バッファに点が無いセルの視点は集計から外す。
"""
import argparse
from datetime import datetime, timezone
import hashlib
import json
from pathlib import Path
import resource
from time import perf_counter

import numpy as np
from plyfile import PlyData
import torch

import occupancy_net as net

CELL = 4
TOL_REL = 0.02
TOL_ABS = 10.0  # 事前登録で固定（試行1の 0.1 から変更した唯一の点）


def sha256(path):
    digest = hashlib.sha256()
    with open(path, 'rb') as stream:
        for chunk in iter(lambda: stream.read(1 << 20), b''):
            digest.update(chunk)
    return digest.hexdigest()


def sparse_points_ply_frame(scene, chain_name):
    """疎点群を保存姿勢の枠から PLY の枠へ移す（p_ply = scale * (M @ p)）。"""
    vertices = PlyData.read(str(scene['root'] / 'sparse_pc.ply'))['vertex'].data
    xyz = np.column_stack([vertices[k] for k in 'xyz']).astype(np.float64)
    matrix, scale = net.candidate_chains(scene)[chain_name]
    moved = xyz @ matrix[:3, :3].T + matrix[:3, 3]
    return (moved * scale).astype(np.float32)


def build_zbuffer(uv, z, valid, width, height, device):
    stride = width // CELL + 1
    nearest = torch.full((stride * (height // CELL + 1),), float('inf'), device=device)
    index = valid.nonzero(as_tuple=True)[0]
    if index.numel():
        cols = (uv[index, 0] / CELL).long()
        rows = (uv[index, 1] / CELL).long()
        key = rows * stride + cols
        nearest.scatter_reduce_(0, key, z[index], reduce='amin', include_self=True)
    return nearest, stride


@torch.no_grad()
def extract_features_vis(scene, chain_name, device, chunk=2_000_000):
    t, grid = scene['transforms'], scene['grid']
    dims = grid['dimensions']
    total = int(np.prod(dims))
    c2w = net.camera_to_world(scene, net.candidate_chains(scene)[chain_name])
    r_max = net.max_valid_radius(t)
    sparse = torch.from_numpy(sparse_points_ply_frame(scene, chain_name)).to(device)
    sums = torch.zeros((total, 3), device=device)
    squares = torch.zeros((total, 3), device=device)
    count = torch.zeros(total, device=device)
    n_valid = n_visible = n_occluded = n_nodata = 0
    centers = net.voxel_centers(grid, torch.arange(total, device=device), device)
    for frame, pose in zip(t['frames'], c2w):
        image = torch.from_numpy(net.load_image(scene, frame).copy()).to(device)
        image = image.permute(2, 0, 1)[None].float() / 255
        w2c = net.world_to_camera(pose)
        uv_s, z_s, valid_s = net.project(sparse, w2c, t, r_max)
        zbuf, stride = build_zbuffer(uv_s, z_s, valid_s, t['w'], t['h'], device)
        for start in range(0, total, chunk):
            uv, z, valid = net.project(centers[start:start + chunk], w2c, t, r_max)
            index = valid.nonzero(as_tuple=True)[0]
            if not index.numel():
                continue
            cols = (uv[index, 0] / CELL).long()
            rows = (uv[index, 1] / CELL).long()
            zb = zbuf[rows * stride + cols]
            has_data = torch.isfinite(zb)
            visible_local = has_data & (z[index] <= zb * (1 + TOL_REL) + TOL_ABS)
            n_valid += int(index.numel())
            n_visible += int(visible_local.sum())
            n_occluded += int((has_data & ~visible_local).sum())
            n_nodata += int((~has_data).sum())
            keep = index[visible_local]
            if not keep.numel():
                continue
            rgb = net.sample_pixels(image, uv[keep])
            keep = keep + start
            sums[keep] += rgb
            squares[keep] += rgb * rgb
            count[keep] += 1
    del centers, sparse
    divisor = count.clamp_min(1)[:, None]
    mean = sums.div_(divisor)
    std = squares.div_(divisor).sub_(mean * mean).clamp_min_(0).sqrt_()
    features = np.empty((7, *dims), dtype=np.float32)
    for c in range(3):
        features[c] = mean[:, c].reshape(dims).cpu().numpy()
        features[3 + c] = std[:, c].reshape(dims).cpu().numpy()
    features[6] = count.reshape(dims).cpu().numpy()
    stats = {
        'projected_valid_pairs': n_valid,
        'visible_pairs': n_visible,
        'occluded_pairs': n_occluded,
        'no_zbuffer_data_pairs': n_nodata,
        'visible_ratio_of_valid': n_visible / n_valid if n_valid else 0.0,
        'occluded_ratio_of_valid': n_occluded / n_valid if n_valid else 0.0,
        'no_zbuffer_data_ratio_of_valid': n_nodata / n_valid if n_valid else 0.0,
    }
    return features, stats


@torch.no_grad()
def verify_sample(scene, chain_name, features, device, n_voxels=200, seed=0):
    """抽出とは独立な経路（numpy の z バッファ＋ボクセルごとのループ）で検算する。"""
    t, grid = scene['transforms'], scene['grid']
    total = int(np.prod(grid['dimensions']))
    rng = np.random.default_rng(seed)
    pick = np.sort(rng.choice(total, min(n_voxels, total), replace=False))
    centers = net.voxel_centers(grid, torch.from_numpy(pick).long().to(device), device)
    c2w = net.camera_to_world(scene, net.candidate_chains(scene)[chain_name])
    r_max = net.max_valid_radius(t)
    sparse = torch.from_numpy(sparse_points_ply_frame(scene, chain_name)).to(device)
    stride = t['w'] // CELL + 1
    n_cells = stride * (t['h'] // CELL + 1)
    sums = np.zeros((len(pick), 3))
    squares = np.zeros((len(pick), 3))
    count = np.zeros(len(pick))
    for frame, pose in zip(t['frames'], c2w):
        image = torch.from_numpy(net.load_image(scene, frame).copy()).to(device)
        image = image.permute(2, 0, 1)[None].float() / 255
        w2c = net.world_to_camera(pose)
        uv_s, z_s, valid_s = net.project(sparse, w2c, t, r_max)
        uv_s, z_s, valid_s = uv_s.cpu().numpy(), z_s.cpu().numpy(), valid_s.cpu().numpy()
        zbuf = np.full(n_cells, np.inf)
        sel = np.flatnonzero(valid_s)
        if len(sel):
            cols = (uv_s[sel, 0] / CELL).astype(np.int64)
            rows = (uv_s[sel, 1] / CELL).astype(np.int64)
            np.minimum.at(zbuf, rows * stride + cols, z_s[sel])
        uv, z, valid = net.project(centers, w2c, t, r_max)
        uv, z, valid = uv.cpu().numpy(), z.cpu().numpy(), valid.cpu().numpy()
        for j in range(len(pick)):
            if not valid[j]:
                continue
            col = int(uv[j, 0] / CELL)
            row = int(uv[j, 1] / CELL)
            zb = zbuf[row * stride + col]
            if not np.isfinite(zb) or z[j] > zb * (1 + TOL_REL) + TOL_ABS:
                continue
            rgb = net.sample_pixels(
                image, torch.from_numpy(uv[j:j + 1]).to(device)).cpu().numpy()[0]
            sums[j] += rgb
            squares[j] += rgb * rgb
            count[j] += 1
    flat = features.reshape(7, -1)
    got_count = flat[6, pick].astype(np.float64)
    divisor = np.maximum(count, 1)[:, None]
    mean = sums / divisor
    std = np.sqrt(np.maximum(squares / divisor - mean * mean, 0))
    got_mean = flat[0:3, pick].T.astype(np.float64)
    got_std = flat[3:6, pick].T.astype(np.float64)
    return {
        'voxels': int(len(pick)),
        'count_mismatch_voxels': int((got_count != count).sum()),
        'max_abs_mean': float(np.abs(got_mean - mean).max()),
        'max_abs_std': float(np.abs(got_std - std).max()),
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--dataset', type=Path, required=True)
    parser.add_argument('--out', type=Path, required=True)
    parser.add_argument('--scenes', nargs='+',
                        default=['vegetation', 'library', 'redwoods2'])
    parser.add_argument('--device', default='cuda')
    parser.add_argument('--chain', default='D_Ainv_scale')
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    for name in args.scenes:
        start = perf_counter()
        torch.cuda.reset_peak_memory_stats()
        scene = net.load_scene(args.dataset, name)
        values, stats = extract_features_vis(scene, args.chain, args.device)
        path = args.out / f'{name}_features.npy'
        np.save(path, values)
        check = verify_sample(scene, args.chain, values, args.device)
        count = values[6]
        info = {
            'scene': name,
            'created_at': datetime.now(timezone.utc).isoformat(timespec='seconds'),
            'chain': args.chain,
            'channels': list(net.CHANNELS),
            'shape': list(values.shape),
            'dtype': str(values.dtype),
            'frame_count': len(scene['transforms']['frames']),
            'visibility': {
                'cell_px': CELL,
                'tolerance_formula': 'z <= zb * 1.02 + 10.0',
                'tolerance_relative': TOL_REL,
                'tolerance_absolute': TOL_ABS,
                'zbuffer_source': 'sparse_pc.ply (COLMAP sparse points), min z per 4px cell',
                'missing_cell_handling': 'その視点は集計から外す',
                **stats,
            },
            'view_count': {'mean': float(count.mean()), 'median': float(np.median(count)),
                           'max': float(count.max()),
                           'zero_ratio': float((count == 0).mean())},
            'independent_check': check,
            'elapsed_seconds': perf_counter() - start,
            'peak_cuda_allocated_mib': torch.cuda.max_memory_allocated() / 2**20,
            'process_max_rss_mib': resource.getrusage(resource.RUSAGE_SELF).ru_maxrss / 1024,
            'code_sha256': sha256(Path(__file__)),
        }
        net.write_json(args.out / f'{name}_features.json', info)
        print(name, json.dumps({k: info[k] for k in
                                ('visibility', 'view_count', 'independent_check',
                                 'elapsed_seconds')}, ensure_ascii=False), flush=True)
        del values, count


if __name__ == '__main__':
    main()
