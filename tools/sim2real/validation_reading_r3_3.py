#!/usr/bin/env python3
"""段階2 ラウンド3 試行R3-3：検証で選んだ読みの集計。

規則は 事前登録（R3-0）で固定したもの：学習2シーン（vegetation・library）の
全ボクセル合算 PR 曲線（閾値 0.00〜1.00、0.01 刻み、予測ありは確率 >= 閾値）で
合算 IoU が最大になる閾値を t* とし、同点の場合は最も小さい閾値を選ぶ。
t* は学習2シーンからのみ決める。redwoods2 は閾値選択に使わない。
定義（metrics・PR 曲線）は eval_r2.py と同一にする。
"""
import json
from pathlib import Path

import numpy as np

from eval_r2 import metrics_at

HOME = Path.home()
BASE = HOME / 'occupancy-net-trial'
DATASET = HOME / 'occupancy-dataset'
PRED = BASE / 'runs-r3' / 'r3-3' / 'predictions'
OUT = BASE / 'runs-r3' / 'r3-3' / 'eval' / 'validation_reading.json'
SCENES = ('vegetation', 'library', 'redwoods2')
TRAIN_SCENES = ('vegetation', 'library')


def ground_truth_path(dataset_root, scene):
    occupancy_dir = dataset_root / scene / 'occupancy'
    runs = sorted(path for path in occupancy_dir.iterdir() if path.is_dir())
    if len(runs) != 1:
        raise ValueError(f'{occupancy_dir}: expected one run directory, found {len(runs)}')
    return runs[0] / 'occupancy.npy'


def counts_at(probabilities, truth, threshold):
    predicted = probabilities >= threshold
    tp = int(np.count_nonzero(predicted & truth))
    pc = int(np.count_nonzero(predicted))
    tc = int(np.count_nonzero(truth))
    return tp, pc, tc


def main():
    probs, truths = {}, {}
    for scene in SCENES:
        probs[scene] = np.load(PRED / f'{scene}_pred.npy')
        truths[scene] = np.load(ground_truth_path(DATASET, scene)).astype(bool)
        assert probs[scene].shape == truths[scene].shape, scene
    best = None
    for step in range(101):
        threshold = step / 100
        tp = pc = tc = 0
        for scene in TRAIN_SCENES:
            a, b, c = counts_at(probs[scene], truths[scene], threshold)
            tp += a
            pc += b
            tc += c
        union = pc + tc - tp
        iou = tp / union if union else 0.0
        if best is None or iou > best[1]:
            best = (threshold, iou, tp, pc, tc)
    t_star, pooled_iou, tp, pc, tc = best
    union = pc + tc - tp
    report = {
        'rule': 'R3-0  の規則：学習2シーン合算 PR 曲線で合算 IoU 最大の閾値（同点は最小）',
        't_star': t_star,
        'training_scenes_pooled': {
            'threshold': t_star,
            'iou': pooled_iou,
            'precision': tp / pc if pc else 0.0,
            'recall': tp / tc if tc else 0.0,
            'predicted_occupied_voxels': pc,
            'ground_truth_occupied_voxels': tc,
            'true_positive_voxels': tp,
        },
        'scenes': {scene: metrics_at(probs[scene], truths[scene], t_star)
                   for scene in SCENES},
    }
    OUT.parent.mkdir(parents=True, exist_ok=True)
    OUT.write_text(json.dumps(report, ensure_ascii=False, indent=2) + '\n', encoding='utf-8')
    print(json.dumps(report, ensure_ascii=False))


if __name__ == '__main__':
    main()
