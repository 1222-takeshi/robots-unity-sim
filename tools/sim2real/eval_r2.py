#!/usr/bin/env python3
"""ラウンド2の評価：2つの固定した読みで再集計する。

主たる読みは閾値 = pos_weight / (1 + pos_weight)、参考の読みは 0.5。
PR 曲線（0.01 刻み）と高さ帯ごとの precision・recall も記録する。
可視化（BEV・スライス）は主たる読みで作る。合格線は設けない。
"""
import argparse
import json
from pathlib import Path

import numpy as np

SCENES = ("vegetation", "library", "redwoods2")
REFERENCE_THRESHOLD = 0.5
HEIGHT_PERCENTAGES = (25, 50, 75)


def metrics_at(probabilities, truth, threshold):
    predicted = probabilities >= threshold
    tp = int(np.count_nonzero(predicted & truth))
    pc = int(np.count_nonzero(predicted))
    tc = int(np.count_nonzero(truth))
    union = pc + tc - tp
    return {
        "threshold": float(threshold),
        "iou": tp / union if union else 0.0,
        "precision": tp / pc if pc else 0.0,
        "recall": tp / tc if tc else 0.0,
        "predicted_occupied_voxels": pc,
        "ground_truth_occupied_voxels": tc,
        "predicted_ratio": pc / truth.size,
        "true_positive_voxels": tp,
    }


def height_bands(probabilities, truth, thresholds):
    h = truth.shape[1]
    edges = [0, h // 4, h // 2, 3 * h // 4, h]
    bands = {}
    for i in range(4):
        lo, hi = edges[i], edges[i + 1]
        sub_truth = truth[:, lo:hi, :]
        entry = {"h_range": [lo, hi]}
        for label, threshold in thresholds.items():
            predicted = probabilities[:, lo:hi, :] >= threshold
            tp = int(np.count_nonzero(predicted & sub_truth))
            pc = int(np.count_nonzero(predicted))
            tc = int(np.count_nonzero(sub_truth))
            entry[label] = {
                "precision": tp / pc if pc else 0.0,
                "recall": tp / tc if tc else 0.0,
                "predicted_occupied_voxels": pc,
                "ground_truth_occupied_voxels": tc,
            }
        bands[f"band_{i}"] = entry
    return bands


def pr_curve(probabilities, truth):
    tc = int(np.count_nonzero(truth))
    rows = []
    for step in range(101):
        threshold = step / 100
        predicted = probabilities >= threshold
        tp = int(np.count_nonzero(predicted & truth))
        pc = int(np.count_nonzero(predicted))
        rows.append({
            "threshold": threshold,
            "precision": tp / pc if pc else 0.0,
            "recall": tp / tc if tc else 0.0,
            "predicted_occupied_voxels": pc,
        })
    return rows


def save_visualizations(output_dir, scene, probabilities, truth, threshold):
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.colors import ListedColormap
    from matplotlib.patches import Patch

    predicted = probabilities >= threshold

    def draw(ax, values, title, cmap="gray_r", vmax=1):
        ax.imshow(values.T, origin="lower", interpolation="nearest",
                  cmap=cmap, vmin=0, vmax=vmax)
        ax.set(title=title, xlabel="u", ylabel="v")

    truth_bev = truth.max(axis=1)
    predicted_bev = predicted.max(axis=1)
    difference = truth_bev.astype(np.uint8) + 2 * predicted_bev.astype(np.uint8)
    colors = ["#ffffff", "#4477aa", "#ee6677", "#228833"]
    labels = ["Empty", "FN", "FP", "TP"]

    fig, axes = plt.subplots(1, 3, figsize=(12, 4.5), layout="constrained")
    try:
        fig.suptitle(f"{scene} · BEV (max over h) · threshold {threshold:.4f}")
        draw(axes[0], truth_bev, "Ground truth")
        draw(axes[1], predicted_bev, "Prediction")
        draw(axes[2], difference, "BEV difference", ListedColormap(colors), 3)
        axes[2].legend(
            handles=[Patch(facecolor=color, edgecolor="0.5", label=label)
                     for color, label in zip(colors, labels)],
            loc="upper center", bbox_to_anchor=(0.5, -0.13), ncol=4,
        )
        fig.savefig(output_dir / f"{scene}_bev.png", dpi=150)
    finally:
        plt.close(fig)

    height_indices = {p: truth.shape[1] * p // 100 for p in HEIGHT_PERCENTAGES}
    fig, axes = plt.subplots(3, 2, figsize=(8, 11), layout="constrained")
    try:
        fig.suptitle(f"{scene} · horizontal slices · threshold {threshold:.4f}")
        for row, (percent, height) in enumerate(height_indices.items()):
            position = f"{percent}% (h={height})"
            draw(axes[row, 0], truth[:, height, :], f"Ground truth · {position}")
            draw(axes[row, 1], predicted[:, height, :], f"Prediction · {position}")
        fig.savefig(output_dir / f"{scene}_slices.png", dpi=150)
    finally:
        plt.close(fig)
    return height_indices


def ground_truth_path(dataset_root, scene):
    occupancy_dir = dataset_root / scene / "occupancy"
    runs = sorted(path for path in occupancy_dir.iterdir() if path.is_dir())
    if len(runs) != 1:
        raise ValueError(f"{occupancy_dir}: expected one run directory, found {len(runs)}")
    return runs[0] / "occupancy.npy"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--predictions", type=Path, required=True)
    parser.add_argument("--dataset", type=Path, required=True)
    parser.add_argument("--output-dir", type=Path, required=True)
    parser.add_argument("--pos-weight", type=float, required=True)
    parser.add_argument("--label", default="")
    args = parser.parse_args()

    primary = args.pos_weight / (1 + args.pos_weight)
    thresholds = {"primary": primary, "reference_0.5": REFERENCE_THRESHOLD}
    args.output_dir.mkdir(parents=True, exist_ok=True)
    report = {
        "label": args.label,
        "pos_weight": args.pos_weight,
        "primary_threshold": primary,
        "primary_threshold_formula": "pos_weight / (1 + pos_weight)",
        "reference_threshold": REFERENCE_THRESHOLD,
        "threshold_comparison": ">=",
        "zero_denominator_value": 0.0,
        "scenes": {},
    }
    curves = {}
    lines = [
        f"# ラウンド2 評価 {args.label}".rstrip(),
        "",
        f"主たる読み：閾値 {primary:.6f}（= pos_weight {args.pos_weight:.4f} / (1 + pos_weight)）。"
        "参考の読み：閾値 0.5。合格線は設けない。",
        "",
        "| Scene | 読み | IoU | Precision | Recall | 予測占有数 | 正解占有数 | 予測占有の割合 |",
        "| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: |",
    ]
    for scene in SCENES:
        pred_path = args.predictions / f"{scene}_pred.npy"
        probabilities = np.load(pred_path)
        truth = np.load(ground_truth_path(args.dataset, scene)).astype(bool)
        if probabilities.shape != truth.shape:
            raise ValueError(f"{scene}: shape {probabilities.shape} != {truth.shape}")
        entry = {
            "prediction_path": str(pred_path),
            "shape_u_h_v": list(truth.shape),
            "readings": {label: metrics_at(probabilities, truth, t)
                         for label, t in thresholds.items()},
            "height_bands": height_bands(probabilities, truth, thresholds),
        }
        curves[scene] = pr_curve(probabilities, truth)
        entry["slice_height_indices"] = save_visualizations(
            args.output_dir, scene, probabilities, truth, primary)
        report["scenes"][scene] = entry
        for label in thresholds:
            m = entry["readings"][label]
            lines.append(
                f"| {scene} | {label} | {m['iou']:.4f} | {m['precision']:.4f} | "
                f"{m['recall']:.4f} | {m['predicted_occupied_voxels']} | "
                f"{m['ground_truth_occupied_voxels']} | {m['predicted_ratio']:.4f} |")
        print(scene, {k: (round(v["iou"], 4), round(v["precision"], 4), round(v["recall"], 4))
                      for k, v in entry["readings"].items()}, flush=True)
    (args.output_dir / "metrics_r2.json").write_text(
        json.dumps(report, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    (args.output_dir / "pr_curves.json").write_text(
        json.dumps(curves, indent=2) + "\n", encoding="utf-8")
    (args.output_dir / "summary.md").write_text("\n".join(lines) + "\n", encoding="utf-8")
    print("written:", args.output_dir)


if __name__ == "__main__":
    main()
