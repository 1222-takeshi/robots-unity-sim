#!/usr/bin/env python3
"""ラウンド3R3-2：z バッファを稠密化した特徴抽出。

試行1（R2-1、extract_features_vis）との違いはこの1点だけ：可視性判定に使う
z バッファの源を COLMAP 疎点群の投影から、COLMAP patch_match_stereo の
geometric 深度マップ（歪み除去後の画像の格子）へ変える。深度は PLY の枠の
単位へ換算（深度 × dataparser scale）し、歪み除去後の画像の 4px セルごとに
有効な深度（> 0 かつ有限）の最小値を zb とする。ボクセル中心の照会は、
中心の正規化した視線から歪み除去後の画素座標を求めてセルを引く。
可視の条件は試行1の登録どおり z <= zb * 1.02 + 0.1。
z バッファにデータが無いセル（および深度マップの外）の視点は集計から外す。
RGB の取得（歪みあり画像からのサンプリング）は試行1と同一。
正解生成元の 3DGS ガウシアン中心は深度の源に使わない。
"""
import argparse
from datetime import datetime, timezone
import hashlib
import json
from pathlib import Path
import resource
import struct
from time import perf_counter

import numpy as np
import torch

import occupancy_net as net

CELL = 4
TOL_REL = 0.02
TOL_ABS = 0.1  # voxel_size（PLY の枠の単位）

HOME = Path.home()
WORKSPACES = {
    'vegetation': HOME / 'gs-slam-spike/gaussian-slam/run1c/colmap/dense-matched',
    'library': HOME / 'gs-slam-spike/a3-prep/library/colmap/dense-matched',
    'redwoods2': HOME / 'gs-slam-spike/a3-prep/redwoods2/colmap/dense-matched',
}


def sha256(path):
    digest = hashlib.sha256()
    with open(path, 'rb') as stream:
        for chunk in iter(lambda: stream.read(1 << 20), b''):
            digest.update(chunk)
    return digest.hexdigest()


def read_undistorted_camera(workspace):
    """dense-matched の sparse/cameras.bin から単一の PINHOLE カメラを読む。"""
    data = (workspace / 'sparse/cameras.bin').read_bytes()
    (n,) = struct.unpack_from('<Q', data, 0)
    if n != 1:
        raise ValueError(f'カメラが 1 台ではありません: {n}')
    cid, mid, w, h = struct.unpack_from('<IIQQ', data, 8)
    if mid != 1:
        raise ValueError(f'PINHOLE ではありません: model_id={mid}')
    fx, fy, cx, cy = struct.unpack_from('<4d', data, 8 + 24)
    return {'fx': fx, 'fy': fy, 'cx': cx, 'cy': cy, 'w': int(w), 'h': int(h)}


def read_depth_map(path):
    raw = path.read_bytes()
    parts = raw.split(b'&', 3)
    w, h, c = int(parts[0]), int(parts[1]), int(parts[2])
    if c != 1:
        raise ValueError(f'深度マップのチャンネル数が 1 ではありません: {path}')
    return np.frombuffer(parts[3], dtype=np.float32).reshape(h, w).copy()


def depth_path(workspace, model_name):
    return workspace / 'stereo/depth_maps' / f'{model_name}.geometric.bin'


def build_dense_zbuffer(depth, scale, device):
    """深度マップ（歪み除去後の格子）から 4px セルの最小深度バッファを作る。"""
    h, w = depth.shape
    stride = w // CELL + 1
    d = torch.from_numpy(depth).to(device)
    valid = torch.isfinite(d) & (d > 0)
    rows = torch.arange(h, device=device)[:, None] // CELL
    cols = torch.arange(w, device=device)[None, :] // CELL
    key = (rows * stride + cols)[valid]
    nearest = torch.full((stride * (h // CELL + 1),), float('inf'), device=device)
    if key.numel():
        nearest.scatter_reduce_(0, key, (d * scale)[valid],
                                reduce='amin', include_self=True)
    return nearest, stride, float(valid.float().mean())


@torch.no_grad()
def extract_features_dense(scene, chain_name, device, chunk=2_000_000):
    t, grid = scene['transforms'], scene['grid']
    dims = grid['dimensions']
    total = int(np.prod(dims))
    matrix, scale = net.candidate_chains(scene)[chain_name]
    c2w = net.camera_to_world(scene, (matrix, scale))
    r_max = net.max_valid_radius(t)
    workspace = WORKSPACES[scene['name']]
    cam_u = read_undistorted_camera(workspace)
    names = json.loads((workspace.parent / 'frame-names.json').read_text())
    sums = torch.zeros((total, 3), device=device)
    squares = torch.zeros((total, 3), device=device)
    count = torch.zeros(total, device=device)
    n_valid = n_visible = n_occluded = n_nodata = 0
    depth_valid_fractions = []
    centers = net.voxel_centers(grid, torch.arange(total, device=device), device)
    for frame, pose in zip(t['frames'], c2w):
        image = torch.from_numpy(net.load_image(scene, frame).copy()).to(device)
        image = image.permute(2, 0, 1)[None].float() / 255
        w2c = net.world_to_camera(pose)
        model_name = names[Path(frame['file_path']).name]
        depth = read_depth_map(depth_path(workspace, model_name))
        if depth.shape != (cam_u['h'], cam_u['w']):
            raise ValueError(f'深度マップの寸法がカメラと違います: {model_name}')
        zbuf, stride, valid_fraction = build_dense_zbuffer(depth, scale, device)
        depth_valid_fractions.append(valid_fraction)
        m = torch.as_tensor(w2c, dtype=centers.dtype, device=device)
        for start in range(0, total, chunk):
            part = centers[start:start + chunk]
            uv, z, valid = net.project(part, w2c, t, r_max)
            index = valid.nonzero(as_tuple=True)[0]
            if not index.numel():
                continue
            cam = part[index] @ m[:3, :3].T + m[:3, 3]
            xn = cam[:, 0] / z[index]
            yn = cam[:, 1] / z[index]
            uu = cam_u['fx'] * xn + cam_u['cx']
            vv = cam_u['fy'] * yn + cam_u['cy']
            inside = (uu >= 0) & (uu < cam_u['w']) & (vv >= 0) & (vv < cam_u['h'])
            cols = torch.where(inside, (uu / CELL).long(),
                               torch.zeros_like(index))
            rows = torch.where(inside, (vv / CELL).long(),
                               torch.zeros_like(index))
            zb = zbuf[rows * stride + cols]
            has_data = inside & torch.isfinite(zb)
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
    del centers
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
    depth_info = {
        'workspace': str(workspace),
        'frame_names': str(workspace.parent / 'frame-names.json'),
        'undistorted_camera': cam_u,
        'depth_valid_pixel_fraction_mean': float(np.mean(depth_valid_fractions)),
        'depth_valid_pixel_fraction_min': float(np.min(depth_valid_fractions)),
        'depth_valid_pixel_fraction_max': float(np.max(depth_valid_fractions)),
        'depth_scale_to_ply': scale,
    }
    return features, stats, depth_info


@torch.no_grad()
def verify_sample(scene, chain_name, features, device, n_voxels=200, seed=0):
    """抽出とは独立な経路（numpy の z バッファ＋ボクセルごとのループ）で検算する。"""
    t, grid = scene['transforms'], scene['grid']
    total = int(np.prod(grid['dimensions']))
    rng = np.random.default_rng(seed)
    pick = np.sort(rng.choice(total, min(n_voxels, total), replace=False))
    centers = net.voxel_centers(grid, torch.from_numpy(pick).long().to(device), device)
    matrix, scale = net.candidate_chains(scene)[chain_name]
    c2w = net.camera_to_world(scene, (matrix, scale))
    r_max = net.max_valid_radius(t)
    workspace = WORKSPACES[scene['name']]
    cam_u = read_undistorted_camera(workspace)
    names = json.loads((workspace.parent / 'frame-names.json').read_text())
    stride = cam_u['w'] // CELL + 1
    n_cells = stride * (cam_u['h'] // CELL + 1)
    sums = np.zeros((len(pick), 3))
    squares = np.zeros((len(pick), 3))
    count = np.zeros(len(pick))
    centers_np = centers.cpu().numpy()
    for frame, pose in zip(t['frames'], c2w):
        image = torch.from_numpy(net.load_image(scene, frame).copy()).to(device)
        image = image.permute(2, 0, 1)[None].float() / 255
        w2c = net.world_to_camera(pose)
        model_name = names[Path(frame['file_path']).name]
        depth = read_depth_map(depth_path(workspace, model_name))
        zbuf = np.full(n_cells, np.inf)
        valid_d = np.isfinite(depth) & (depth > 0)
        rows_d, cols_d = np.nonzero(valid_d)
        if len(rows_d):
            np.minimum.at(zbuf, (rows_d // CELL) * stride + (cols_d // CELL),
                          depth[valid_d] * scale)
        uv, z, valid = net.project(centers, w2c, t, r_max)
        uv, z, valid = uv.cpu().numpy(), z.cpu().numpy(), valid.cpu().numpy()
        cam = centers_np @ w2c[:3, :3].T + w2c[:3, 3]
        for j in range(len(pick)):
            if not valid[j]:
                continue
            xn = cam[j, 0] / z[j]
            yn = cam[j, 1] / z[j]
            uu = cam_u['fx'] * xn + cam_u['cx']
            vv = cam_u['fy'] * yn + cam_u['cy']
            if not (0 <= uu < cam_u['w'] and 0 <= vv < cam_u['h']):
                continue
            zb = zbuf[int(vv / CELL) * stride + int(uu / CELL)]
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
        values, stats, depth_info = extract_features_dense(
            scene, args.chain, args.device)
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
                'tolerance_formula': 'z <= zb * 1.02 + 0.1',
                'tolerance_relative': TOL_REL,
                'tolerance_absolute': TOL_ABS,
                'zbuffer_source': 'COLMAP patch_match_stereo geometric depth maps '
                                  '(dense-matched workspaces), min depth*scale per '
                                  '4px cell on the undistorted image grid',
                'missing_cell_handling': 'その視点は集計から外す',
                **stats,
            },
            'depth_maps': depth_info,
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
