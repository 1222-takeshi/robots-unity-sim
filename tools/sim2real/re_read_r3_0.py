#!/usr/bin/env python3
"""段階2 ラウンド3 試行R3-0：検証で選んだ読みの併記。再学習なし。

事前登録（コメント）で固定した規則：
- 対象は保存済み予測のみ。再学習・再推論はしない。
- モデルごとに、学習2シーン（vegetation・library）の全ボクセル合算 PR 曲線
  （閾値 0.00〜1.00、0.01 刻み、予測ありは確率 >= 閾値）から、合算 IoU が
  最大になる閾値を t* とする。同点の場合は最も小さい閾値を選ぶ。
- t* は学習2シーンからのみ決める。redwoods2 は閾値選択に使わない。
- 従来の読み（主たる読み＝pos_weight/(1+pos_weight)、参考＝0.5）も同じ定義で
  再計算し、公表済み metrics_r2.json と照合する。
- PR 曲線上の最良 IoU は「上限の参考値」として記録するに留める。
定義（metrics_at、PR 曲線、正解パス）は eval_r2.py と同一にする。
"""
import json
from pathlib import Path

import numpy as np

BASE = Path.home() / "occupancy-net-trial"
DATASET = Path.home() / "occupancy-dataset"
OUT = Path(__file__).resolve().parent
SCENES = ("vegetation", "library", "redwoods2")
TRAIN_SCENES = ("vegetation", "library")
REFERENCE_THRESHOLD = 0.5

MODELS = [
    ("2-c", "2-c（ベースライン）", BASE / "runs" / "predictions",
     BASE / "runs-r2" / "r2-0" / "eval" / "metrics_r2.json"),
    ("trial1", "試行1（R2-1）", BASE / "runs-r2" / "r2-1" / "predictions",
     BASE / "runs-r2" / "r2-1" / "eval" / "metrics_r2.json"),
    ("trial2", "試行2（R2-1-tol）", BASE / "runs-r2" / "r2-1-tol" / "predictions",
     BASE / "runs-r2" / "r2-1-tol" / "eval" / "metrics_r2.json"),
    ("trial3", "試行3（R2-2）", BASE / "runs-r2" / "r2-2" / "predictions",
     BASE / "runs-r2" / "r2-2" / "eval" / "metrics_r2.json"),
    ("trial4", "試行4（R2-3）", BASE / "runs-r2" / "r2-3" / "predictions",
     BASE / "runs-r2" / "r2-3" / "eval" / "metrics_r2.json"),
    ("trial5", "試行5（R2-4）", BASE / "runs-r2" / "r2-4" / "predictions",
     BASE / "runs-r2" / "r2-4" / "eval" / "metrics_r2.json"),
]


def ground_truth_path(dataset_root, scene):
    occupancy_dir = dataset_root / scene / "occupancy"
    runs = sorted(path for path in occupancy_dir.iterdir() if path.is_dir())
    if len(runs) != 1:
        raise ValueError(f"{occupancy_dir}: expected one run directory, found {len(runs)}")
    return runs[0] / "occupancy.npy"


def metrics_from_counts(tp, pc, tc, size, threshold):
    union = pc + tc - tp
    return {
        "threshold": float(threshold),
        "iou": tp / union if union else 0.0,
        "precision": tp / pc if pc else 0.0,
        "recall": tp / tc if tc else 0.0,
        "predicted_occupied_voxels": int(pc),
        "ground_truth_occupied_voxels": int(tc),
        "predicted_ratio": pc / size if size else 0.0,
        "true_positive_voxels": int(tp),
    }


def counts_at(probabilities, truth, threshold):
    predicted = probabilities >= threshold
    tp = int(np.count_nonzero(predicted & truth))
    pc = int(np.count_nonzero(predicted))
    tc = int(np.count_nonzero(truth))
    return tp, pc, tc


def curve_counts(probabilities, truth):
    """eval_r2.py の pr_curve と同じ閾値格子で (threshold, tp, pc, tc) を返す。"""
    tc = int(np.count_nonzero(truth))
    rows = []
    for step in range(101):
        threshold = step / 100
        predicted = probabilities >= threshold
        tp = int(np.count_nonzero(predicted & truth))
        pc = int(np.count_nonzero(predicted))
        rows.append((threshold, tp, pc, tc))
    return rows


def main():
    truths = {}
    for scene in SCENES:
        truths[scene] = np.load(ground_truth_path(DATASET, scene)).astype(bool)

    report = {
        "issue": 345,
        "rule": ("学習2シーン合算 PR 曲線（0.01 刻み）で合算 IoU 最大の閾値。"
                 "同点は最も小さい閾値。redwoods2 は閾値選択に使わない。"),
        "models": {},
    }
    for key, label, pred_dir, metrics_path in MODELS:
        published = json.loads(metrics_path.read_text(encoding="utf-8"))
        pos_weight = float(published["pos_weight"])
        primary = pos_weight / (1 + pos_weight)
        entry = {
            "label": label,
            "predictions_dir": str(pred_dir),
            "published_metrics": str(metrics_path),
            "pos_weight": pos_weight,
            "primary_threshold": primary,
            "scenes": {},
            "crosscheck": {},
        }
        probs = {}
        for scene in SCENES:
            probabilities = np.load(pred_dir / f"{scene}_pred.npy")
            truth = truths[scene]
            if probabilities.shape != truth.shape:
                raise ValueError(
                    f"{key}/{scene}: shape {probabilities.shape} != {truth.shape}")
            probs[scene] = probabilities
            tc = int(np.count_nonzero(truth))
            mean_prob = float(np.mean(probabilities, dtype=np.float64))
            gt_rate = tc / truth.size
            entry["scenes"][scene] = {
                "shape_u_h_v": list(truth.shape),
                "calibration": {
                    "mean_predicted_probability": mean_prob,
                    "ground_truth_occupancy_rate": gt_rate,
                    "ratio_mean_to_rate": mean_prob / gt_rate if gt_rate else 0.0,
                },
            }
        # 学習2シーン合算の PR 曲線と t* の選択
        curves = {scene: curve_counts(probs[scene], truths[scene])
                  for scene in TRAIN_SCENES}
        pooled = []
        for i in range(101):
            threshold = curves[TRAIN_SCENES[0]][i][0]
            tp = sum(curves[s][i][1] for s in TRAIN_SCENES)
            pc = sum(curves[s][i][2] for s in TRAIN_SCENES)
            tc = sum(curves[s][i][3] for s in TRAIN_SCENES)
            union = pc + tc - tp
            pooled.append({
                "threshold": threshold, "tp": tp, "pc": pc, "tc": tc,
                "iou": tp / union if union else 0.0,
                "precision": tp / pc if pc else 0.0,
                "recall": tp / tc if tc else 0.0,
            })
        best_iou = max(row["iou"] for row in pooled)
        chosen = min(row["threshold"] for row in pooled if row["iou"] == best_iou)
        chosen_row = next(row for row in pooled if row["threshold"] == chosen)
        entry["chosen_threshold"] = chosen
        entry["training_pooled_at_chosen"] = {
            "threshold": chosen,
            "iou": chosen_row["iou"],
            "precision": chosen_row["precision"],
            "recall": chosen_row["recall"],
            "predicted_occupied_voxels": chosen_row["pc"],
            "ground_truth_occupied_voxels": chosen_row["tc"],
            "true_positive_voxels": chosen_row["tp"],
        }
        # シーン別の各読み
        for scene in SCENES:
            probabilities = probs[scene]
            truth = truths[scene]
            size = truth.size
            scene_entry = entry["scenes"][scene]
            for name, t in (("validation_chosen", chosen),
                            ("primary", primary),
                            ("reference_0.5", REFERENCE_THRESHOLD)):
                tp, pc, tc = counts_at(probabilities, truth, t)
                scene_entry[name] = metrics_from_counts(tp, pc, tc, size, t)
            rows = curve_counts(probabilities, truth)
            best = None
            for threshold, tp, pc, tc in rows:
                union = pc + tc - tp
                iou = tp / union if union else 0.0
                if best is None or iou > best["iou"]:
                    best = {"threshold": threshold, "iou": iou}
            scene_entry["pr_best_reference"] = best
            # 公表値との照合（主たる読み・参考の読み）
            pub = published["scenes"][scene]["readings"]
            check = {}
            for name, pub_name in (("primary", "primary"),
                                   ("reference_0.5", "reference_0.5")):
                mine = scene_entry[name]
                theirs = pub[pub_name]
                check[name] = {
                    "counts_match": (
                        mine["predicted_occupied_voxels"]
                        == theirs["predicted_occupied_voxels"]
                        and mine["true_positive_voxels"]
                        == theirs["true_positive_voxels"]),
                    "max_abs_diff": max(
                        abs(mine["iou"] - theirs["iou"]),
                        abs(mine["precision"] - theirs["precision"]),
                        abs(mine["recall"] - theirs["recall"])),
                }
            entry["crosscheck"][scene] = check
        report["models"][key] = entry
        print(key, "t*=", chosen, "pooled IoU=", round(best_iou, 4),
              "redwoods2 chosen IoU=",
              round(entry["scenes"]["redwoods2"]["validation_chosen"]["iou"], 4),
              flush=True)

    (OUT / "results.json").write_text(
        json.dumps(report, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print("written:", OUT / "results.json")


if __name__ == "__main__":
    main()
