#!/usr/bin/env python3
"""Evaluate aligned (u, h, v) occupancy grids from stage 2-c."""

import argparse
import json
from pathlib import Path

import numpy as np


SCENES = ("vegetation", "library", "redwoods2")
THRESHOLD = 0.5
HEIGHT_PERCENTAGES = (25, 50, 75)


def occupancy_metrics(predicted, truth):
    true_positive = int(np.count_nonzero(predicted & truth))
    predicted_count = int(np.count_nonzero(predicted))
    truth_count = int(np.count_nonzero(truth))
    union = predicted_count + truth_count - true_positive
    return {
        "iou": true_positive / union if union else 0.0,
        "precision": true_positive / predicted_count if predicted_count else 0.0,
        "recall": true_positive / truth_count if truth_count else 0.0,
        "predicted_occupied_voxels": predicted_count,
        "ground_truth_occupied_voxels": truth_count,
    }


def ground_truth_path(dataset_root, scene):
    occupancy_dir = dataset_root / scene / "occupancy"
    runs = sorted(path for path in occupancy_dir.iterdir() if path.is_dir())
    if len(runs) != 1:
        raise ValueError(f"{occupancy_dir}: expected one run directory, found {len(runs)}")
    return runs[0] / "occupancy.npy"


def read_grids(prediction_path, truth_path):
    probabilities = np.load(prediction_path, mmap_mode="r", allow_pickle=False)
    truth = np.load(truth_path, mmap_mode="r", allow_pickle=False)
    if truth.ndim != 3 or not all(truth.shape):
        raise ValueError(f"{truth_path}: expected a nonempty 3-D grid")
    if truth.dtype != np.bool_:
        if not np.issubdtype(truth.dtype, np.integer) or not np.all((truth == 0) | (truth == 1)):
            raise ValueError(f"{truth_path}: expected boolean or integer 0/1 ground truth")
        truth = truth.astype(bool)
    if probabilities.shape != truth.shape:
        raise ValueError(
            f"{prediction_path}: shape {probabilities.shape} != ground truth {truth.shape}"
        )
    if probabilities.dtype != np.float32 or not np.all(
        (probabilities >= 0) & (probabilities <= 1)
    ):
        raise ValueError(f"{prediction_path}: expected float32 probabilities in [0, 1]")
    return probabilities >= THRESHOLD, truth


def save_visualizations(output_dir, scene, predicted, truth, height_indices):
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.colors import ListedColormap
    from matplotlib.patches import Patch

    def draw(ax, values, title, cmap="gray_r", vmax=1):
        ax.imshow(values.T, origin="lower", interpolation="nearest",
                  cmap=cmap, vmin=0, vmax=vmax)
        ax.set(title=title, xlabel="u", ylabel="v")

    truth_bev = truth.max(axis=1)
    predicted_bev = predicted.max(axis=1)
    # 0: empty, 1: FN, 2: FP, 3: TP, classified after height projection.
    difference = truth_bev.astype(np.uint8) + 2 * predicted_bev.astype(np.uint8)
    colors = ["#ffffff", "#4477aa", "#ee6677", "#228833"]
    labels = ["Empty", "FN", "FP", "TP"]

    fig, axes = plt.subplots(1, 3, figsize=(12, 4.5), layout="constrained")
    try:
        fig.suptitle(f"{scene} · BEV (max over h)")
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

    fig, axes = plt.subplots(3, 2, figsize=(8, 11), layout="constrained")
    try:
        fig.suptitle(f"{scene} · horizontal slices")
        for row, (percent, height) in enumerate(height_indices.items()):
            position = f"{percent}% (h={height})"
            draw(axes[row, 0], truth[:, height, :], f"Ground truth · {position}")
            draw(axes[row, 1], predicted[:, height, :], f"Prediction · {position}")
        fig.savefig(output_dir / f"{scene}_slices.png", dpi=150)
    finally:
        plt.close(fig)


def prediction_paths(source):
    if source.is_dir():
        return {
            scene: source / f"{scene}_pred.npy"
            for scene in SCENES
            if (source / f"{scene}_pred.npy").is_file()
        }
    if source.is_file():
        for scene in SCENES:
            if source.name == f"{scene}_pred.npy":
                return {scene: source}
        raise ValueError(f"{source}: expected a filename of the form <scene>_pred.npy")
    raise FileNotFoundError(source)


def evaluate(source, dataset_root, output_dir):
    paths = prediction_paths(source)
    if not paths:
        raise ValueError(f"{source}: no supported scene predictions found")
    missing = [scene for scene in SCENES if scene not in paths]
    report = {
        "threshold": THRESHOLD,
        "threshold_comparison": ">=",
        "zero_denominator_value": 0.0,
        "unevaluated_scenes": missing,
        "scenes": {},
    }
    lines = [
        "# Occupancy evaluation",
        "",
        "Prediction is occupied when probability ≥ 0.5. A metric with a zero denominator is recorded as 0.",
        "",
        "| Scene | IoU | Precision | Recall | Predicted occupied | Ground truth occupied |",
        "| --- | ---: | ---: | ---: | ---: | ---: |",
    ]
    output_dir.mkdir(parents=True, exist_ok=True)
    for scene, path in paths.items():
        truth_path = ground_truth_path(dataset_root, scene)
        predicted, truth = read_grids(path, truth_path)
        height_indices = {percent: truth.shape[1] * percent // 100
                          for percent in HEIGHT_PERCENTAGES}
        metrics = occupancy_metrics(predicted, truth)
        save_visualizations(output_dir, scene, predicted, truth, height_indices)
        report["scenes"][scene] = {
            **metrics,
            "prediction_path": str(path.resolve()),
            "ground_truth_path": str(truth_path.resolve()),
            "shape_u_h_v": list(truth.shape),
            "slice_height_indices": height_indices,
        }
        lines.append(
            f"| {scene} | {metrics['iou']:.6f} | {metrics['precision']:.6f} | "
            f"{metrics['recall']:.6f} | {metrics['predicted_occupied_voxels']} | "
            f"{metrics['ground_truth_occupied_voxels']} |"
        )
    if missing:
        lines.extend(["", "Unevaluated scenes in this invocation: " + ", ".join(missing) + "."])
    (output_dir / "metrics.json").write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    (output_dir / "summary.md").write_text("\n".join(lines) + "\n", encoding="utf-8")
    print(f"Evaluated {', '.join(paths)}. Results: {output_dir}")


def self_test():
    truth = np.zeros((4, 2, 2), dtype=bool)
    truth[:2, 0, 0] = True
    shifted = np.zeros_like(truth)
    shifted[1:, :, :] = truth[:-1, :, :]
    cases = [
        ("perfect match", truth, truth, (1.0, 1.0, 1.0, 2, 2)),
        ("empty prediction with occupied ground truth", np.zeros_like(truth), truth,
         (0.0, 0.0, 0.0, 0, 2)),
        ("one-voxel shift", shifted, truth, (1 / 3, 0.5, 0.5, 2, 2)),
        ("both grids empty", np.zeros_like(truth), np.zeros_like(truth),
         (0.0, 0.0, 0.0, 0, 0)),
    ]
    print("Zero-denominator convention: 0 for IoU, precision, and recall.")
    for name, predicted, reference, expected in cases:
        metrics = occupancy_metrics(predicted, reference)
        if tuple(metrics.values()) != expected:
            raise AssertionError(f"{name}: got {metrics}, expected {expected}")
        print(f"PASS {name}: {json.dumps(metrics)}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--predictions", type=Path, help="<scene>_pred.npy or a directory of predictions")
    parser.add_argument("--dataset-root", type=Path, help="dataset containing the scene directories")
    parser.add_argument("--output-dir", type=Path, help="directory for JSON, Markdown and PNG outputs")
    parser.add_argument("--self-test", action="store_true", help="run the synthetic metric checks")
    args = parser.parse_args()
    if args.self_test:
        if any((args.predictions, args.dataset_root, args.output_dir)):
            parser.error("--self-test is a standalone mode")
        self_test()
        return
    if not all((args.predictions, args.dataset_root, args.output_dir)):
        parser.error("evaluation requires --predictions, --dataset-root, and --output-dir")
    try:
        evaluate(args.predictions.expanduser(), args.dataset_root.expanduser(),
                 args.output_dir.expanduser())
    except (OSError, ValueError) as error:
        parser.exit(1, f"error: {error}\n")


if __name__ == "__main__":
    main()
