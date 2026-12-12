#!/usr/bin/env python3
"""ラウンド2R2-0 の診断（a）（b）。方法は Issue の事前登録追記で固定済み。

（a）2-c の保存済み予測（閾値 0.5 の読み）について、偽陽性が推論タイル境界と
カメラ視線方向のどちらに沿うかを測る。
（b）一様サンプリング（2-c の選び方）でのパッチ内占有率の分布を測る。
"""
import argparse
import json
from pathlib import Path

import numpy as np
import torch

import occupancy_net as net

SCENES = ("vegetation", "library", "redwoods2")
CELL = 4
TN_SAMPLE_MAX = 200_000
PATCHES = 10_000
PATCH = 32


def window_starts(length, window=32, stride=16):
    starts = list(range(0, length - window + 1, stride))
    if starts[-1] != length - window:
        starts.append(length - window)
    return starts


def boundary_distance(shape):
    """軸ごとに最も近い境界平面までの距離を作り、3軸の最小を返す。"""
    distance = None
    for axis, length in enumerate(shape):
        planes = sorted(set(window_starts(length)) |
                        {s + 32 for s in window_starts(length)})
        index = np.arange(length)
        d = np.min(np.abs(index[:, None] - np.array(planes)[None, :]), axis=1)
        view = [1, 1, 1]
        view[axis] = length
        d = d.reshape(view)
        distance = d if distance is None else np.minimum(distance, d)
    return distance


def diagnose_a_scene(scene, pred_dir, device):
    probabilities = np.load(pred_dir / f"{scene['name']}_pred.npy")
    truth = np.load(scene['run'] / 'occupancy.npy').astype(bool)
    predicted = probabilities >= 0.5
    fp = predicted & ~truth
    tp = predicted & truth
    tn = ~predicted & ~truth

    d_tile = boundary_distance(truth.shape)
    near = d_tile <= 1
    result = {
        "counts": {"fp": int(fp.sum()), "tp": int(tp.sum()), "tn": int(tn.sum()),
                   "all": int(truth.size)},
        "tile_boundary": {
            "fp_near_rate": float(near[fp].mean()) if fp.any() else 0.0,
            "all_near_rate": float(near.mean()),
            "tp_near_rate": float(near[tp].mean()) if tp.any() else 0.0,
        },
    }

    # 視線方向の被影：正解占有ボクセル中心のセル最小深度より奥にあるか。
    grid = scene['grid']
    t = scene['transforms']
    chain = net.candidate_chains(scene)['D_Ainv_scale']
    c2w = net.camera_to_world(scene, chain)
    r_max = net.max_valid_radius(t)
    width_cells = t['w'] // CELL + 1
    n_cells = width_cells * (t['h'] // CELL + 1)

    gt_flat = torch.from_numpy(np.flatnonzero(truth)).long().to(device)
    gt_centers = net.voxel_centers(grid, gt_flat, device)
    rng = np.random.default_rng(0)
    tn_flat_all = np.flatnonzero(tn)
    tn_pick = rng.choice(tn_flat_all, min(TN_SAMPLE_MAX, len(tn_flat_all)), replace=False)
    query_sets = {
        "fp": np.flatnonzero(fp),
        "tp": np.flatnonzero(tp),
        "tn_sample": np.sort(tn_pick),
    }
    shadowed = {}
    centers_cache = {}
    for label, flat in query_sets.items():
        centers_cache[label] = net.voxel_centers(
            grid, torch.from_numpy(flat).long().to(device), device)
        shadowed[label] = torch.zeros(len(flat), dtype=torch.bool, device=device)

    for frame, pose in zip(t['frames'], c2w):
        w2c = net.world_to_camera(pose)
        uv, z, valid = net.project(gt_centers, w2c, t, r_max)
        index = valid.nonzero(as_tuple=True)[0]
        cols = (uv[index, 0] / CELL).long()
        rows = (uv[index, 1] / CELL).long()
        key = rows * width_cells + cols
        nearest = torch.full((n_cells,), float('inf'), device=device)
        nearest.scatter_reduce_(0, key, z[index], reduce='amin', include_self=True)
        for label, centers in centers_cache.items():
            if len(centers) == 0:
                continue
            for start in range(0, len(centers), 2_000_000):
                part = centers[start:start + 2_000_000]
                uv_q, z_q, valid_q = net.project(part, w2c, t, r_max)
                idx = valid_q.nonzero(as_tuple=True)[0]
                if not idx.numel():
                    continue
                cols_q = (uv_q[idx, 0] / CELL).long()
                rows_q = (uv_q[idx, 1] / CELL).long()
                key_q = rows_q * width_cells + cols_q
                hit = nearest[key_q] < z_q[idx]
                shadowed[label][start + idx[hit]] = True
    result["view_shadow"] = {
        label: (float(shadowed[label].float().mean()) if len(shadowed[label]) else 0.0)
        for label in query_sets
    }
    result["tn_sampled"] = int(len(query_sets["tn_sample"]))
    return result


def diagnose_b_scene(scene):
    truth = np.load(scene['run'] / 'occupancy.npy').astype(np.int64)
    table = np.zeros([n + 1 for n in truth.shape], dtype=np.int64)
    table[1:, 1:, 1:] = truth
    table = table.cumsum(0).cumsum(1).cumsum(2)

    def box_sum(a, b, c):
        a2, b2, c2 = a + PATCH, b + PATCH, c + PATCH
        return (table[a2, b2, c2] - table[a, b2, c2] - table[a2, b, c2]
                - table[a2, b2, c] + table[a, b, c2] + table[a, b2, c]
                + table[a2, b, c] - table[a, b, c])

    rng = np.random.default_rng(0)
    starts = np.stack([rng.integers(0, n - PATCH + 1, PATCHES) for n in truth.shape], 1)
    counts = np.array([box_sum(a, b, c) for a, b, c in starts], dtype=np.float64)
    ratio = counts / PATCH ** 3
    quantiles = [0, 25, 50, 75, 90, 99, 100]
    return {
        "patches": PATCHES,
        "seed": 0,
        "zero_positive_ratio": float((counts == 0).mean()),
        "positive_ratio_mean": float(ratio.mean()),
        "positive_ratio_quantiles": {
            str(q): float(np.percentile(ratio, q)) for q in quantiles
        },
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--dataset", type=Path, required=True)
    parser.add_argument("--predictions", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--device", default="cuda")
    args = parser.parse_args()

    report = {"diagnosis_a": {}, "diagnosis_b": {}}
    for name in SCENES:
        scene = net.load_scene(args.dataset, name)
        report["diagnosis_b"][name] = diagnose_b_scene(scene)
        print(name, "b:", report["diagnosis_b"][name], flush=True)
        report["diagnosis_a"][name] = diagnose_a_scene(scene, args.predictions, args.device)
        print(name, "a:", json.dumps(report["diagnosis_a"][name]), flush=True)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(report, ensure_ascii=False, indent=2) + "\n",
                           encoding="utf-8")
    print("written:", args.output)


if __name__ == "__main__":
    main()
