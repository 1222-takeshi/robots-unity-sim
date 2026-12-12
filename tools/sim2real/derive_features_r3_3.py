#!/usr/bin/env python3
"""段階2 ラウンド3 試行R3-3：試行1（R2-1）の特徴へ空き空間の
証拠チャンネル free_count を付加した特徴を作る。

土台の7チャンネルは試行1の保存済み特徴を無変更でコピーする（特徴抽出は再実行しない）。
free_count は、試行1と同じ z バッファ（COLMAP 疎点群 sparse_pc.ply、4px セルごとの
最小 z、座標変換チェーン D_Ainv_scale）を使い、ボクセル中心が zb より手前
（z < zb、許容幅なし）にあるフレーム数を数える。セルにデータの無いフレームは
集計から外す。RGB はサンプリングしない。正解生成元の 3DGS ガウシアン中心は使わない。
"""
import hashlib
import json
from datetime import datetime, timezone
from pathlib import Path
import resource
from time import perf_counter

import numpy as np
import torch

import occupancy_net as net
import extract_features_vis as vis

HOME = Path.home()
SRC = HOME / 'occupancy-net-trial' / 'runs-r2' / 'r2-1' / 'features'
DST = HOME / 'occupancy-net-trial' / 'runs-r3' / 'r3-3' / 'features'
DATASET = HOME / 'occupancy-dataset'
SCENES = ['vegetation', 'library', 'redwoods2']
CHAIN = 'D_Ainv_scale'
CHANNELS = ['mean_r', 'mean_g', 'mean_b', 'std_r', 'std_g', 'std_b',
            'view_count', 'free_count']


def sha256(path):
    digest = hashlib.sha256()
    with open(path, 'rb') as stream:
        for chunk in iter(lambda: stream.read(1 << 20), b''):
            digest.update(chunk)
    return digest.hexdigest()


@torch.no_grad()
def count_free(scene, chain_name, device, chunk=2_000_000):
    """試行1の extract_features_vis と同じ投影・z バッファで通過フレーム数を数える。"""
    t, grid = scene['transforms'], scene['grid']
    dims = grid['dimensions']
    total = int(np.prod(dims))
    c2w = net.camera_to_world(scene, net.candidate_chains(scene)[chain_name])
    r_max = net.max_valid_radius(t)
    sparse = torch.from_numpy(vis.sparse_points_ply_frame(scene, chain_name)).to(device)
    free = torch.zeros(total, device=device)
    n_valid = n_hasdata = n_pass = 0
    centers = net.voxel_centers(grid, torch.arange(total, device=device), device)
    for frame, pose in zip(t['frames'], c2w):
        w2c = net.world_to_camera(pose)
        uv_s, z_s, valid_s = net.project(sparse, w2c, t, r_max)
        zbuf, stride = vis.build_zbuffer(uv_s, z_s, valid_s, t['w'], t['h'], device)
        for start in range(0, total, chunk):
            uv, z, valid = net.project(centers[start:start + chunk], w2c, t, r_max)
            index = valid.nonzero(as_tuple=True)[0]
            if not index.numel():
                continue
            cols = (uv[index, 0] / vis.CELL).long()
            rows = (uv[index, 1] / vis.CELL).long()
            zb = zbuf[rows * stride + cols]
            has_data = torch.isfinite(zb)
            passed = has_data & (z[index] < zb)
            n_valid += int(index.numel())
            n_hasdata += int(has_data.sum())
            n_pass += int(passed.sum())
            keep = index[passed]
            if keep.numel():
                free[keep + start] += 1
    del centers, sparse
    stats = {
        'projected_valid_pairs': n_valid,
        'has_zbuffer_data_pairs': n_hasdata,
        'pass_through_pairs': n_pass,
        'no_zbuffer_data_pairs': n_valid - n_hasdata,
        'pass_ratio_of_valid': n_pass / n_valid if n_valid else 0.0,
        'pass_ratio_of_has_data': n_pass / n_hasdata if n_hasdata else 0.0,
    }
    return free.reshape(dims).cpu().numpy().astype(np.float32), stats


@torch.no_grad()
def verify_free(scene, chain_name, free, device, n_voxels=200, seed=0):
    """抽出とは独立な経路（numpy の z バッファ＋ボクセルごとのループ）で検算する。"""
    t, grid = scene['transforms'], scene['grid']
    total = int(np.prod(grid['dimensions']))
    rng = np.random.default_rng(seed)
    pick = np.sort(rng.choice(total, min(n_voxels, total), replace=False))
    centers = net.voxel_centers(grid, torch.from_numpy(pick).long().to(device), device)
    c2w = net.camera_to_world(scene, net.candidate_chains(scene)[chain_name])
    r_max = net.max_valid_radius(t)
    sparse = torch.from_numpy(vis.sparse_points_ply_frame(scene, chain_name)).to(device)
    stride = t['w'] // vis.CELL + 1
    n_cells = stride * (t['h'] // vis.CELL + 1)
    count = np.zeros(len(pick))
    for frame, pose in zip(t['frames'], c2w):
        w2c = net.world_to_camera(pose)
        uv_s, z_s, valid_s = net.project(sparse, w2c, t, r_max)
        uv_s, z_s, valid_s = uv_s.cpu().numpy(), z_s.cpu().numpy(), valid_s.cpu().numpy()
        zbuf = np.full(n_cells, np.inf)
        sel = np.flatnonzero(valid_s)
        if len(sel):
            cols = (uv_s[sel, 0] / vis.CELL).astype(np.int64)
            rows = (uv_s[sel, 1] / vis.CELL).astype(np.int64)
            np.minimum.at(zbuf, rows * stride + cols, z_s[sel])
        uv, z, valid = net.project(centers, w2c, t, r_max)
        uv, z, valid = uv.cpu().numpy(), z.cpu().numpy(), valid.cpu().numpy()
        for j in range(len(pick)):
            if not valid[j]:
                continue
            col = int(uv[j, 0] / vis.CELL)
            row = int(uv[j, 1] / vis.CELL)
            zb = zbuf[row * stride + col]
            if np.isfinite(zb) and z[j] < zb:
                count[j] += 1
    got = free.reshape(-1)[pick].astype(np.float64)
    return {
        'voxels': int(len(pick)),
        'count_mismatch_voxels': int((got != count).sum()),
        'max_abs_diff': float(np.abs(got - count).max()),
    }


def main():
    DST.mkdir(parents=True, exist_ok=True)
    device = 'cuda'
    for name in SCENES:
        start = perf_counter()
        torch.cuda.reset_peak_memory_stats()
        src_npy = SRC / f'{name}_features.npy'
        src_info = json.loads((SRC / f'{name}_features.json').read_text(encoding='utf-8'))
        values = np.load(src_npy)
        assert values.ndim == 4 and values.shape[0] == 7, (name, values.shape)
        scene = net.load_scene(DATASET, name)
        free, stats = count_free(scene, CHAIN, device)
        check = verify_free(scene, CHAIN, free, device)
        derived = np.concatenate([values, free[None]], axis=0).astype(np.float32)
        assert np.array_equal(derived[:7], values), name
        src_vis = src_info['visibility']
        crosscheck = {
            'projected_valid_pairs_match_trial1': (
                stats['projected_valid_pairs'] == src_vis['projected_valid_pairs']),
            'no_zbuffer_data_pairs_match_trial1': (
                stats['no_zbuffer_data_pairs'] == src_vis['no_zbuffer_data_pairs']),
            'has_data_pairs_equal_visible_plus_occluded_trial1': (
                stats['has_zbuffer_data_pairs']
                == src_vis['visible_pairs'] + src_vis['occluded_pairs']),
        }
        out = DST / f'{name}_features.npy'
        np.save(out, derived)
        info = {
            'scene': name,
            'created_at': datetime.now(timezone.utc).isoformat(timespec='seconds'),
            'derived_from': str(src_npy),
            'derived_from_sha256': sha256(src_npy),
            'source_channels': src_info['channels'],
            'source_created_at': src_info['created_at'],
            'channels': CHANNELS,
            'shape': list(derived.shape),
            'dtype': str(derived.dtype),
            'frame_count': src_info['frame_count'],
            'chain': CHAIN,
            'free_count_channel': {
                'definition': ('ボクセル中心の投影が有効で、4px セルに z バッファのデータがあり、'
                               '中心の深度 z が zb より小さい（z < zb）フレームの数。'
                               'セルにデータの無いフレームは集計から外す。'),
                'zbuffer_source': 'sparse_pc.ply (COLMAP sparse points), min z per 4px cell',
                'tolerance': 'なし（可視判定の z <= zb * 1.02 + 0.1 とは別の数え方）',
                'stored_value': '生のフレーム数（float32）。入力時は view_count と同様に全フレーム数で割る',
                **stats,
            },
            'crosscheck_with_trial1': crosscheck,
            'independent_check': check,
            'first7_channels_unchanged': True,
            'elapsed_seconds': perf_counter() - start,
            'peak_cuda_allocated_mib': torch.cuda.max_memory_allocated() / 2**20,
            'process_max_rss_mib': resource.getrusage(resource.RUSAGE_SELF).ru_maxrss / 1024,
            'code_sha256': sha256(Path(__file__)),
        }
        net.write_json(DST / f'{name}_features.json', info)
        print(name, json.dumps({'free_count': stats, 'crosscheck': crosscheck,
                                'independent_check': check,
                                'free>0_ratio': float((free > 0).mean()),
                                'free_max': float(free.max())}, ensure_ascii=False), flush=True)
        del values, derived, free


if __name__ == '__main__':
    main()
