#!/usr/bin/env python3
"""R3-0 の results.json から summary.md を生成する。"""
import json
from pathlib import Path

HERE = Path(__file__).resolve().parent
d = json.loads((HERE / "results.json").read_text(encoding="utf-8"))
out = HERE / "summary.md"
L = []
L.append("# R3-0 再読み（検証で選んだ読み）")
L.append("")
L.append("規則：" + d["rule"])
L.append("")
L.append("| モデル | t* | 合算 IoU | 合算 P | 合算 R | 合算予測数 |")
L.append("| --- | ---: | ---: | ---: | ---: | ---: |")
for k, m in d["models"].items():
    t = m["training_pooled_at_chosen"]
    L.append("| %s | %.2f | %.4f | %.4f | %.4f | %d |" % (
        m["label"], m["chosen_threshold"], t["iou"], t["precision"],
        t["recall"], t["predicted_occupied_voxels"]))
L.append("")
L.append("| モデル | シーン | 検証で選んだ読み IoU | P | R | 予測数 | 主たる読み IoU | 参考 IoU | PR最良（上限の参考値） | その閾値 |")
L.append("| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |")
for k, m in d["models"].items():
    for s, se in m["scenes"].items():
        vc, pr, rf, pb = (se["validation_chosen"], se["primary"],
                          se["reference_0.5"], se["pr_best_reference"])
        L.append("| %s | %s | %.4f | %.4f | %.4f | %d | %.4f | %.4f | %.4f | %.2f |" % (
            m["label"], s, vc["iou"], vc["precision"], vc["recall"],
            vc["predicted_occupied_voxels"], pr["iou"], rf["iou"],
            pb["iou"], pb["threshold"]))
L.append("")
L.append("| モデル | シーン | 予測確率の平均 | 正解の占有率 | 比 |")
L.append("| --- | --- | ---: | ---: | ---: |")
for k, m in d["models"].items():
    for s, se in m["scenes"].items():
        c = se["calibration"]
        L.append("| %s | %s | %.4f | %.4f | %.2f |" % (
            m["label"], s, c["mean_predicted_probability"],
            c["ground_truth_occupancy_rate"], c["ratio_mean_to_rate"]))
out.write_text("\n".join(L) + "\n", encoding="utf-8")
print("written", out, out.stat().st_size)
