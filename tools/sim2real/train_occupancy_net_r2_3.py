#!/usr/bin/env python3
"""軽量占有ネットワークの CLI：check-frame → features → train → predict の順に実行する。

手順は 占有ネットワーク試行の記録（ミラーには含めない） を参照。
"""
import argparse
from datetime import datetime, timezone
import hashlib
from pathlib import Path
import resource
from time import perf_counter

import numpy as np
import torch
import torch.nn.functional as F

import occupancy_net as net


SCENES = ['vegetation', 'library', 'redwoods2']
TRAIN_SCENES = ['vegetation', 'library']
# 座標変換の合格条件（check-frame）。
MIN_CORRELATION = 0.5
MIN_MARGIN = 0.2


def now():
    return datetime.now(timezone.utc).isoformat(timespec='seconds')


def sha256(path):
    digest = hashlib.sha256()
    with open(path, 'rb') as stream:
        for chunk in iter(lambda: stream.read(1 << 20), b''):
            digest.update(chunk)
    return digest.hexdigest()


def max_rss_mib():
    return resource.getrusage(resource.RUSAGE_SELF).ru_maxrss / 1024


def check_frame(args):
    report = {'created_at': now(), 'seed': args.seed,
              'criteria': {'min_color_correlation': MIN_CORRELATION,
                           'min_margin_over_control_and_other_chains': MIN_MARGIN},
              'scenes': {}}
    lines = ['座標変換の検証（PLY の不透明なガウシアン中心を画像へ投影し、色の相関を見る）', '']
    passed, adopted = True, set()
    for name in args.scenes:
        scene = net.load_scene(args.dataset, name)
        result = net.check_frames(scene, args.runs / 'frame_overlays', args.device,
                                  n_points=args.points, n_frames=args.frames, seed=args.seed)
        candidates = result['candidates']
        # 十分な数のフレームで評価できた候補だけを比べる。
        score = {k: v['mean_color_correlation'] for k, v in candidates.items()
                 if v['frames_with_correlation'] >= args.frames // 2}
        best = max(score, key=score.get)
        runner_up = max((v for k, v in score.items() if k != best), default=0.0)
        top = candidates[best]
        ok = (score[best] >= MIN_CORRELATION
              and score[best] - runner_up >= MIN_MARGIN
              and score[best] - top['mean_control_correlation'] >= MIN_MARGIN)
        result.update(best_chain=best, passed=ok)
        report['scenes'][name] = result
        passed &= ok
        adopted.add(best)
        lines.append(f'[{name}] 採用候補 {best} / 判定 {"OK" if ok else "NG"}')
        for key, v in candidates.items():
            corr = v['mean_color_correlation']
            lines.append(
                f"  {key:18s} 画像内 {v['mean_in_image_ratio']:.3f}  前方 {v['mean_in_front_ratio']:.3f}  "
                f"色相関 {'  -  ' if corr is None else f'{corr:.3f}'} "
                f"(評価できたフレーム {v['frames_with_correlation']})  "
                f"カメラが PLY p1-p99 内 {v['camera_inside_ply_p1_p99_ratio']:.3f} / "
                f"グリッド内 {v['camera_inside_grid_ratio']:.3f}  カメラ高さ中央値 {v['camera_height_median']:.3f}")
        lines.append(f"  対照（別フレームとの色相関、採用候補） {top['mean_control_correlation']:.3f}")
        g = result['grid_check']
        lines.append(f"  グリッド復元: 不透明中心の占有率 {g['occupied_ratio_at_opaque_centers']:.3f}"
                     f"（全ボクセル {g['occupied_ratio_all_voxels']:.4f}）、"
                     f"往復誤差 {g['voxel_center_roundtrip_max_error']:.2e} ボクセル")
        s = result['sparse_pc_with_saved_poses']
        lines.append(f"  疎点群×保存姿勢（投影式の確認）: 画像内 {s['mean_in_image_ratio']:.3f}、"
                     f"色相関 {s['mean_color_correlation']:.3f}、対照 {s['mean_control_correlation']:.3f}")
        lines.append('')
    passed &= len(adopted) == 1
    report['passed'] = bool(passed)
    report['adopted_chain'] = adopted.pop() if len(adopted) == 1 else None
    report['adopted_chain_definition'] = (
        'D_Ainv_scale: pose_ply = D @ inv(A) @ pose_saved のあと並進に scale を掛ける'
        '（A = transforms.json の applied_transform、D と scale = meta.json の nerfstudio_dataparser）。'
        'カメラ軸は OpenGL なので投影時に y と z を反転して OpenCV 軸にする。')
    report['matches_expected'] = report['adopted_chain'] == 'D_Ainv_scale'
    lines.append(f"全体判定 {'OK' if passed else 'NG'} / 採用 {report['adopted_chain']} / "
                 f"想定どおり {report['matches_expected']}")
    net.write_json(args.runs / 'frame_check.json', report)
    (args.runs / 'frame_check.txt').write_text('\n'.join(lines) + '\n', encoding='utf-8')
    print('\n'.join(lines))
    if not passed:
        raise SystemExit(1)


def verified_chain(args):
    report = net.load_json(args.runs / 'frame_check.json')
    if not report['passed']:
        raise SystemExit('座標変換の検証が通っていません')
    return report


def features(args):
    report = verified_chain(args)
    args.cache.mkdir(parents=True, exist_ok=True)
    for name in args.scenes:
        if name not in report['scenes']:
            raise SystemExit(f'{name} は座標変換を検証していません')
        start = perf_counter()
        torch.cuda.reset_peak_memory_stats()
        scene = net.load_scene(args.dataset, name)
        values = net.extract_features(scene, report['adopted_chain'], args.device)
        path = args.cache / f'{name}_features.npy'
        np.save(path, values)
        count = values[6]
        info = {
            'scene': name, 'created_at': now(), 'chain': report['adopted_chain'],
            'channels': list(net.CHANNELS), 'shape': list(values.shape), 'dtype': str(values.dtype),
            'frame_count': len(scene['transforms']['frames']),
            'view_count': {'mean': float(count.mean()), 'median': float(np.median(count)),
                           'max': float(count.max()), 'zero_ratio': float((count == 0).mean())},
            'elapsed_seconds': perf_counter() - start,
            'peak_cuda_allocated_mib': torch.cuda.max_memory_allocated() / 2**20,
            'process_max_rss_mib': max_rss_mib(),
        }
        net.write_json(args.cache / f'{name}_features.json', info)
        print(info, flush=True)
        del values, count


def patch_sampling_stats(sampler):
    """PatchSampler が記録したパッチごとの占有率から分布の要約を作る（記録のみ）。"""
    quantiles = [0, 25, 50, 75, 90, 99, 100]

    def summarize(records):
        ratios = np.array([r[2] for r in records], dtype=np.float64)
        return {'patches': int(len(ratios)),
                'positive_ratio_mean': float(ratios.mean()),
                'positive_ratio_quantiles': {
                    str(q): float(np.percentile(ratios, q)) for q in quantiles},
                'zero_positive_ratio': float((ratios == 0).mean())}

    stats = sampler.patch_stats
    result = {'all': summarize(stats),
              'anchored': summarize([r for r in stats if r[1]]),
              'uniform': summarize([r for r in stats if not r[1]]),
              'by_scene': {}}
    for name in sorted({r[0] for r in stats}):
        records = [r for r in stats if r[0] == name]
        result['by_scene'][name] = {
            'all': summarize(records),
            'anchored': summarize([r for r in records if r[1]]),
            'uniform': summarize([r for r in records if not r[1]])}
    return result

def train(args):
    report = verified_chain(args)
    started, start = now(), perf_counter()
    torch.manual_seed(args.seed)
    np.random.seed(args.seed)
    torch.backends.cudnn.benchmark = False
    torch.backends.cudnn.deterministic = True
    torch.use_deterministic_algorithms(True, warn_only=True)

    scenes = [net.load_scene(args.dataset, name) for name in args.scenes]
    occupied, voxels, per_scene = 0, 0, {}
    for scene in scenes:
        target = np.load(scene['run'] / 'occupancy.npy', mmap_mode='r')
        n = int(target.sum(dtype=np.int64))
        per_scene[scene['name']] = {'occupied': n, 'voxels': int(target.size)}
        occupied += n
        voxels += target.size
    pos_weight = (voxels - occupied) / occupied

    sampler = net.PatchSampler(scenes, args.cache, args.patch, args.seed)
    model = net.OccupancyUNet(base=args.base).to(args.device)
    optimizer = torch.optim.AdamW(model.parameters(), lr=args.lr)
    weight = torch.tensor(pos_weight, device=args.device)
    torch.cuda.reset_peak_memory_stats()
    print(f'pos_weight={pos_weight:.6f} parameters={net.count_parameters(model)}', flush=True)

    history, running, positives = [], [], []
    loop_start = perf_counter()
    model.train()
    for step in range(1, args.steps + 1):
        inputs, targets = sampler.batch(args.batch)
        inputs, targets = inputs.to(args.device), targets.to(args.device)
        loss = F.binary_cross_entropy_with_logits(model(inputs), targets, pos_weight=weight)
        optimizer.zero_grad(set_to_none=True)
        loss.backward()
        optimizer.step()
        running.append(loss.detach())
        positives.append(targets.mean())
        if step % args.log_every == 0 or step == args.steps:
            entry = {'step': step, 'mean_loss': float(torch.stack(running).mean()),
                     'patch_positive_ratio': float(torch.stack(positives).mean()),
                     'elapsed_seconds': perf_counter() - loop_start}
            if not np.isfinite(entry['mean_loss']):
                raise SystemExit(f'損失が有限でありません: {entry}')
            history.append(entry)
            print(entry, flush=True)
            running, positives = [], []
    torch.cuda.synchronize()
    loop_seconds = perf_counter() - loop_start

    weights = args.runs / 'weights' / 'occupancy_unet.pt'
    weights.parent.mkdir(parents=True, exist_ok=True)
    torch.save({'state_dict': model.state_dict(), 'base': args.base, 'channels': list(net.CHANNELS),
                'patch': args.patch, 'steps': args.steps, 'seed': args.seed}, weights)
    log = {
        'started_at': started, 'finished_at': now(),
        'train_scenes': args.scenes,
        'conditions': {'optimizer': 'AdamW', 'lr': args.lr,
                       'weight_decay': optimizer.defaults['weight_decay'],
                       'lr_schedule': 'なし（一定）', 'augmentation': 'なし', 'precision': 'float32',
                       'patch': [args.patch] * 3, 'batch': args.batch, 'steps': args.steps,
                       'seed': args.seed},
        'loss': 'BCEWithLogits (pos_weight)',
        'pos_weight': pos_weight,
        'pos_weight_formula': '(学習シーン合計の非占有ボクセル数) / (同 占有ボクセル数)',
        'occupancy_counts': per_scene,
        'patch_sampling': ('バッチの各要素にシーンを順に割り当て（均等）。各バッチで各シーンの'
                           '最初の 1 パッチはアンカー付き（占有ボクセルから一様に選んだアンカーを'
                           '含むことを保証し、アンカーのパッチ内位置はランダム）とし、'
                           '残りは開始位置の一様乱数（R2-3）。'),
        'patch_sampling_stats': patch_sampling_stats(sampler),
        'patch_positive_ratio_mean': float(np.average(
            [h['patch_positive_ratio'] for h in history],
            weights=np.diff([0] + [h['step'] for h in history]))),
        'model': {'name': 'OccupancyUNet', 'base': args.base, 'in_channels': list(net.CHANNELS),
                  'view_count_normalization': 'シーンの全フレーム数で割る',
                  'parameters': net.count_parameters(model)},
        'frame_chain': {'adopted': report['adopted_chain'],
                        'definition': report['adopted_chain_definition'],
                        'color_correlation': {
                            k: v['candidates'][report['adopted_chain']]['mean_color_correlation']
                            for k, v in report['scenes'].items()}},
        'wall_time_seconds': {'training_loop': loop_seconds, 'total': perf_counter() - start},
        'peak_cuda_allocated_mib': torch.cuda.max_memory_allocated() / 2**20,
        'peak_cuda_reserved_mib': torch.cuda.max_memory_reserved() / 2**20,
        'process_max_rss_mib': max_rss_mib(),
        'environment': {'torch': torch.__version__, 'numpy': np.__version__,
                        'device': torch.cuda.get_device_name()},
        'code_sha256': {p.name: sha256(p) for p in (Path(__file__), Path(net.__file__))},
        'weights': str(weights), 'weights_sha256': sha256(weights),
        'history': history,
    }
    net.write_json(args.runs / 'train_log.json', log)
    print({k: log[k] for k in ('wall_time_seconds', 'peak_cuda_allocated_mib',
                               'process_max_rss_mib', 'patch_positive_ratio_mean')})


def predict(args):
    verified_chain(args)
    torch.backends.cudnn.benchmark = False
    torch.backends.cudnn.deterministic = True
    weights = args.weights or args.runs / 'weights' / 'occupancy_unet.pt'
    checkpoint = torch.load(weights, map_location=args.device, weights_only=True)
    model = net.OccupancyUNet(base=checkpoint['base']).to(args.device)
    model.load_state_dict(checkpoint['state_dict'])
    out = args.runs / 'predictions'
    out.mkdir(parents=True, exist_ok=True)
    log = {'created_at': now(), 'weights': str(weights), 'weights_sha256': sha256(weights),
           'window': checkpoint['patch'], 'stride': args.stride,
           'blend': '重なる窓の確率を等しい重みで平均', 'scenes': {}}
    for name in args.scenes:
        start = perf_counter()
        torch.cuda.reset_peak_memory_stats()
        scene = net.load_scene(args.dataset, name)
        values, info = net.open_features(args.cache, name)
        prob, windows = net.predict_grid(model, values, info['frame_count'], args.device,
                                         window=checkpoint['patch'], stride=args.stride,
                                         batch=args.batch)
        if (list(prob.shape) != scene['grid']['dimensions'] or not np.isfinite(prob).all()
                or prob.min() < 0 or prob.max() > 1):
            raise SystemExit(f'{name}: 予測の形状か値が不正です')
        path = out / f'{name}_pred.npy'
        np.save(path, prob)
        log['scenes'][name] = {
            'path': str(path), 'shape': list(prob.shape), 'dtype': str(prob.dtype),
            'axis_order': ['u', 'h', 'v'], 'windows': windows,
            'min': float(prob.min()), 'max': float(prob.max()), 'mean': float(prob.mean()),
            'ratio_ge_0.5': float((prob >= 0.5).mean()), 'sha256': sha256(path),
            'elapsed_seconds': perf_counter() - start,
            'peak_cuda_allocated_mib': torch.cuda.max_memory_allocated() / 2**20,
        }
        print(name, log['scenes'][name], flush=True)
    log['process_max_rss_mib'] = max_rss_mib()
    net.write_json(args.runs / 'predict_log.json', log)


def main():
    home = Path.home()
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest='command', required=True)

    def add(name, function, scenes):
        sub = commands.add_parser(name)
        sub.set_defaults(function=function)
        sub.add_argument('--dataset', type=Path, default=home / 'occupancy-dataset')
        sub.add_argument('--runs', type=Path, default=home / 'occupancy-net-trial' / 'runs')
        sub.add_argument('--scenes', nargs='+', default=scenes)
        sub.add_argument('--device', default='cuda')
        if name != 'check-frame':
            sub.add_argument('--cache', type=Path, default=home / 'occupancy-net-trial' / 'runs' / 'features')
        return sub

    sub = add('check-frame', check_frame, SCENES)
    sub.add_argument('--points', type=int, default=100000)
    sub.add_argument('--frames', type=int, default=12)
    sub.add_argument('--seed', type=int, default=0)

    add('features', features, SCENES)

    sub = add('train', train, TRAIN_SCENES)
    sub.add_argument('--lr', type=float, default=1e-3)
    sub.add_argument('--patch', type=int, default=32)
    sub.add_argument('--batch', type=int, default=8)
    sub.add_argument('--steps', type=int, default=3000)
    sub.add_argument('--seed', type=int, default=0)
    sub.add_argument('--base', type=int, default=24)
    sub.add_argument('--log-every', type=int, default=100)

    sub = add('predict', predict, SCENES)
    sub.add_argument('--weights', type=Path)
    sub.add_argument('--stride', type=int, default=16)
    sub.add_argument('--batch', type=int, default=16)

    args = parser.parse_args()
    args.function(args)


if __name__ == '__main__':
    main()
