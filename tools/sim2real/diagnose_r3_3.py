#!/usr/bin/env python3
"""段階2 ラウンド3 試行R3-3固有の診断。

ボクセルを観測のされ方で3類に分け、各類で予測確率の分布を記録する。
 (a) 未観測：view_count = 0 かつ free_count = 0
 (b) 空きの証拠のみ：view_count = 0 かつ free_count > 0
 (c) 表面が観測された：view_count > 0
各類を正解の占有／非占有で分け、予測確率の平均・分位点と、3つの読みの
閾値以上になる割合を記録する。問い：モデルが (b) と (a) を区別できているか。
"""
import argparse
import json
from pathlib import Path

import numpy as np

SCENES = ('vegetation', 'library', 'redwoods2')
QUANTILES = (0, 25, 50, 75, 90, 99, 100)
CLASSES = ('a_unobserved', 'b_free_only', 'c_surface')


def ground_truth_path(dataset_root, scene):
    occupancy_dir = dataset_root / scene / 'occupancy'
    runs = sorted(path for path in occupancy_dir.iterdir() if path.is_dir())
    if len(runs) != 1:
        raise ValueError(f'{occupancy_dir}: expected one run directory, found {len(runs)}')
    return runs[0] / 'occupancy.npy'


def describe(probabilities, thresholds):
    if probabilities.size == 0:
        return {'voxels': 0}
    return {
        'voxels': int(probabilities.size),
        'mean': float(np.mean(probabilities, dtype=np.float64)),
        'quantiles': {str(q): float(np.percentile(probabilities, q)) for q in QUANTILES},
        'ratio_ge_threshold': {
            label: float((probabilities >= value).mean())
            for label, value in thresholds.items()},
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--features', type=Path, required=True)
    parser.add_argument('--predictions', type=Path, required=True)
    parser.add_argument('--dataset', type=Path, required=True)
    parser.add_argument('--validation-reading', type=Path, required=True)
    parser.add_argument('--pos-weight', type=float, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()

    t_star = json.loads(args.validation_reading.read_text(encoding='utf-8'))['t_star']
    thresholds = {
        'primary': args.pos_weight / (1 + args.pos_weight),
        'reference_0.5': 0.5,
        'validation_chosen': float(t_star),
    }
    report = {'thresholds': thresholds, 'classes': {
        'a_unobserved': 'view_count = 0 かつ free_count = 0',
        'b_free_only': 'view_count = 0 かつ free_count > 0',
        'c_surface': 'view_count > 0'}, 'scenes': {}}
    for scene in SCENES:
        features = np.load(args.features / f'{scene}_features.npy', mmap_mode='r')
        view_count = np.asarray(features[6])
        free_count = np.asarray(features[7])
        prob = np.load(args.predictions / f'{scene}_pred.npy')
        truth = np.load(ground_truth_path(args.dataset, scene)).astype(bool)
        masks = {
            'a_unobserved': (view_count == 0) & (free_count == 0),
            'b_free_only': (view_count == 0) & (free_count > 0),
            'c_surface': view_count > 0,
        }
        entry = {}
        for label in CLASSES:
            mask = masks[label]
            entry[label] = {
                'all': describe(prob[mask], thresholds),
                'gt_occupied': describe(prob[mask & truth], thresholds),
                'gt_empty': describe(prob[mask & ~truth], thresholds),
            }
        report['scenes'][scene] = entry
        brief = {label: (entry[label]['all'].get('voxels'),
                         round(entry[label]['all'].get('mean', -1), 4),
                         round(entry[label]['gt_occupied'].get('mean', -1), 4))
                 for label in CLASSES}
        print(scene, 'class -> (voxels, mean_all, mean_gt_occupied):', brief, flush=True)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(report, ensure_ascii=False, indent=2) + '\n',
                           encoding='utf-8')
    print('written:', args.output)


if __name__ == '__main__':
    main()
