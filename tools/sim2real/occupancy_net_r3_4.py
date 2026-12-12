#!/usr/bin/env python3
"""軽量占有ネットワークの部品。

座標変換とその検証、画像からのボクセル特徴抽出、パッチデータセット、
小型 3D U-Net、全グリッド推論をまとめる。手順は 占有ネットワーク試行の記録（ミラーには含めない）。
numpy・Pillow・torch・plyfile が必要。
"""
import json
from pathlib import Path

import numpy as np
from PIL import Image
from plyfile import PlyData
import torch
from torch import nn
import torch.nn.functional as F


CHANNELS = ('mean_r', 'mean_g', 'mean_b', 'std_r', 'std_g', 'std_b', 'view_count', 'free_count')
SH_C0 = 0.28209479177387814
OPENGL_TO_OPENCV = np.diag([1.0, -1.0, -1.0, 1.0])


def load_json(path):
    return json.loads(Path(path).read_text(encoding='utf-8'))


def write_json(path, data):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(data, ensure_ascii=False, indent=2) + '\n', encoding='utf-8')


def load_scene(dataset, name):
    root = Path(dataset) / name
    runs = sorted((root / 'occupancy').glob('*_occupancy_gt'))
    if len(runs) != 1:
        raise ValueError(f'{name}: 占有 run が 1 件ではありません: {runs}')
    transforms = load_json(root / 'transforms.json')
    if transforms.get('camera_model') != 'OPENCV':
        raise ValueError(f'{name}: camera_model が OPENCV ではありません')
    return {
        'name': name, 'root': root, 'run': runs[0], 'transforms': transforms,
        'meta': load_json(root / 'meta.json'),
        'grid': load_json(runs[0] / 'meta.json')['grid'],
    }


# ---------------------------------------------------------------- 座標変換

def homogeneous(matrix):
    out = np.eye(4)
    out[:3] = np.asarray(matrix, dtype=np.float64)[:3]
    return out


def candidate_chains(scene):
    """保存姿勢の枠から PLY の枠への候補。値は (左から掛ける 4x4, 並進の倍率)。"""
    parser = scene['meta']['nerfstudio_dataparser']
    d = homogeneous(parser['transform'])
    a = homogeneous(scene['transforms']['applied_transform'])
    s = float(parser['scale'])
    inv = np.linalg.inv
    return {
        'D_Ainv_scale': (d @ inv(a), s),
        'D_scale': (d, s),
        'D_A_scale': (d @ a, s),
        'Ainv_D_scale': (inv(a) @ d, s),
        'identity': (np.eye(4), 1.0),
        'D_Ainv_noscale': (d @ inv(a), 1.0),
        'inverse_of_D_Ainv': (inv(d @ inv(a)), 1.0 / s),
    }


def camera_to_world(scene, chain):
    """各フレームの camera-to-world（PLY の枠、OpenGL 軸）を (N,4,4) で返す。"""
    matrix, scale = chain
    poses = np.stack([homogeneous(f['transform_matrix']) for f in scene['transforms']['frames']])
    poses = matrix[None] @ poses
    poses[:, :3, 3] *= scale
    return poses


def world_to_camera(c2w):
    """OpenCV 軸（x 右、y 下、z 前）の world-to-camera。"""
    return np.linalg.inv(c2w @ OPENGL_TO_OPENCV)


def max_valid_radius(t):
    """画像の縁を歪み除去したときの正規化座標の最大半径。

    歪み多項式は画角の外で折り返すことがあるので、これより外の点は投影対象にしない。
    """
    w, h = t['w'], t['h']
    xs, ys = np.linspace(0, w, 101), np.linspace(0, h, 101)
    border = np.concatenate([
        np.stack([xs, np.zeros_like(xs)], 1), np.stack([xs, np.full_like(xs, h)], 1),
        np.stack([np.zeros_like(ys), ys], 1), np.stack([np.full_like(ys, w), ys], 1),
    ])
    k1, k2, p1, p2 = t['k1'], t['k2'], t['p1'], t['p2']
    target = (border - [t['cx'], t['cy']]) / [t['fl_x'], t['fl_y']]
    x, y = target.T.copy()
    for _ in range(100):  # 歪みの逆変換を不動点反復で解く
        r2 = x * x + y * y
        radial = 1 + k1 * r2 + k2 * r2 * r2
        x, y = ((target[:, 0] - 2 * p1 * x * y - p2 * (r2 + 2 * x * x)) / radial,
                (target[:, 1] - p1 * (r2 + 2 * y * y) - 2 * p2 * x * y) / radial)
    r2 = x * x + y * y
    radial = 1 + k1 * r2 + k2 * r2 * r2
    residual = np.stack([x * radial + 2 * p1 * x * y + p2 * (r2 + 2 * x * x),
                         y * radial + p1 * (r2 + 2 * y * y) + 2 * p2 * x * y], 1) - target
    if not np.abs(residual).max() < 1e-6:
        raise ValueError('歪みの逆変換が収束しません')
    return float(np.sqrt(r2).max())


def project(points, w2c, t, r_max, near=1e-3):
    """torch の点群 (N,3) を画素座標（画素中心が +0.5）に投影し、(uv, z, valid) を返す。"""
    m = torch.as_tensor(w2c, dtype=points.dtype, device=points.device)
    cam = points @ m[:3, :3].T + m[:3, 3]
    z = cam[:, 2]
    safe = torch.where(z > near, z, torch.ones_like(z))
    x, y = cam[:, 0] / safe, cam[:, 1] / safe
    r2 = x * x + y * y
    radial = 1 + t['k1'] * r2 + t['k2'] * r2 * r2
    xd = x * radial + 2 * t['p1'] * x * y + t['p2'] * (r2 + 2 * x * x)
    yd = y * radial + t['p1'] * (r2 + 2 * y * y) + 2 * t['p2'] * x * y
    u = t['fl_x'] * xd + t['cx']
    v = t['fl_y'] * yd + t['cy']
    valid = ((z > near) & (r2 <= r_max * r_max)
             & (u >= 0) & (u < t['w']) & (v >= 0) & (v < t['h']))
    return torch.stack([u, v], 1), z, valid


def load_image(scene, frame):
    image = np.asarray(Image.open(scene['root'] / frame['file_path']).convert('RGB'))
    t = scene['transforms']
    if image.shape[:2] != (t['h'], t['w']):
        raise ValueError(f"画像寸法が transforms.json と違います: {frame['file_path']}")
    return image


def sample_pixels(image, uv):
    """image: (1,3,H,W)、uv: (N,2)。双線形補間した (N,3) を返す。"""
    h, w = image.shape[-2:]
    grid = uv / uv.new_tensor([w, h]) * 2 - 1
    out = F.grid_sample(image, grid[None, None], mode='bilinear',
                        padding_mode='border', align_corners=False)
    return out[0, :, 0].T


# ---------------------------------------------------------------- 座標変換の検証

def front_most(uv, z, valid, width, height, cell=4):
    """粗い z バッファで、各セルの最前面付近にある点の添字を返す（簡易の遮蔽判定）。"""
    index = valid.nonzero(as_tuple=True)[0]
    cols = (uv[index, 0] / cell).long()
    rows = (uv[index, 1] / cell).long()
    stride = width // cell + 1
    key = rows * stride + cols
    nearest = torch.full((stride * (height // cell + 1),), float('inf'), device=uv.device)
    nearest.scatter_reduce_(0, key, z[index], reduce='amin', include_self=True)
    return index[z[index] <= nearest[key] * 1.02]


def correlation(a, b):
    a, b = a - a.mean(0), b - b.mean(0)
    denom = torch.sqrt((a * a).sum(0) * (b * b).sum(0)).clamp_min(1e-12)
    return float(((a * b).sum(0) / denom).mean())


def projection_stats(scene, points, colors, c2w, frame_ids, device, overlay_dir=None, tag=''):
    t = scene['transforms']
    r_max = max_valid_radius(t)
    per_frame = []
    images = {i: load_image(scene, t['frames'][i]) for i in frame_ids}
    for position, i in enumerate(frame_ids):
        w2c = world_to_camera(c2w[i])
        uv, z, valid = project(points, w2c, t, r_max)
        entry = {'frame': t['frames'][i]['file_path'], 'in_front_ratio': float((z > 1e-3).float().mean()),
                 'in_image_ratio': float(valid.float().mean())}
        front = front_most(uv, z, valid, t['w'], t['h'])
        entry['front_points'] = int(front.numel())
        if front.numel() >= 100:
            def pixels(image):
                tensor = torch.from_numpy(image.copy()).to(device).permute(2, 0, 1)[None].float() / 255
                return sample_pixels(tensor, uv[front])
            entry['color_correlation'] = correlation(colors[front], pixels(images[i]))
            # 対照：同じ画素位置を別のフレームから取る。内容が合っていれば相関はこれより高い。
            other = frame_ids[(position + len(frame_ids) // 2) % len(frame_ids)]
            entry['control_correlation'] = correlation(colors[front], pixels(images[other]))
            inside = uv[valid] / uv.new_tensor([t['w'], t['h']])
            entry['uv_mean'] = inside.mean(0).tolist()
            entry['uv_std'] = inside.std(0).tolist()
            quad = (inside[:, 0] > 0.5).long() + 2 * (inside[:, 1] > 0.5).long()
            entry['quadrant_ratio'] = (torch.bincount(quad, minlength=4).float() / len(quad)).tolist()
            if overlay_dir is not None and position % max(1, len(frame_ids) // 3) == 0:
                canvas = images[i].copy()
                ij = uv[front].long().cpu().numpy()
                rgb = (colors[front].cpu().numpy() * 255).astype(np.uint8)
                half = np.concatenate([canvas[:, :t['w'] // 2] // 3, canvas[:, t['w'] // 2:]], axis=1)
                for (x, y), c in zip(ij, rgb):
                    if x < t['w'] // 2:  # 左半分は暗くして投影点の色を重ね、右半分は元画像のまま。
                        half[y:y + 3, x:x + 3] = c
                overlay_dir.mkdir(parents=True, exist_ok=True)
                preview = Image.fromarray(half)
                preview.thumbnail((960, 960))
                preview.save(overlay_dir / f"{scene['name']}_{tag}_{Path(t['frames'][i]['file_path']).stem}.jpg")
        per_frame.append(entry)

    def mean(key):
        values = [f[key] for f in per_frame if key in f]
        return float(np.mean(values)) if values else None

    return {
        'mean_in_front_ratio': mean('in_front_ratio'),
        'mean_in_image_ratio': mean('in_image_ratio'),
        'mean_color_correlation': mean('color_correlation'),
        'mean_control_correlation': mean('control_correlation'),
        'frames_with_correlation': sum('color_correlation' in f for f in per_frame),
        'per_frame': per_frame,
    }


def check_frames(scene, overlay_dir, device, n_points=100000, n_frames=12, seed=0):
    rng = np.random.default_rng(seed)
    vertices = PlyData.read(str(scene['root'] / 'splat.ply'))['vertex'].data
    xyz = np.column_stack([vertices[k] for k in 'xyz']).astype(np.float64)
    opaque = np.flatnonzero(vertices['opacity'] > 0)  # sigmoid > 0.5
    pick = rng.choice(opaque, min(n_points, len(opaque)), replace=False)
    points = torch.from_numpy(xyz[pick]).float().to(device)
    dc = np.column_stack([vertices[f'f_dc_{i}'][pick] for i in range(3)])
    colors = torch.from_numpy(np.clip(0.5 + SH_C0 * dc, 0, 1)).float().to(device)
    frame_ids = [int(i) for i in
                 np.linspace(0, len(scene['transforms']['frames']) - 1, n_frames).round()]

    low, high = np.percentile(xyz, [1, 99], axis=0)
    chains = candidate_chains(scene)
    results = {}
    for name, chain in chains.items():
        c2w = camera_to_world(scene, chain)
        stats = projection_stats(
            scene, points, colors, c2w, frame_ids, device,
            overlay_dir if name == 'D_Ainv_scale' else None, name)
        centers = c2w[:, :3, 3]
        stats['camera_inside_ply_p1_p99_ratio'] = float(((centers >= low) & (centers <= high)).all(1).mean())
        grid = scene['grid']
        axes = np.column_stack([grid['axes'][k] for k in ('axis_u', 'up_axis', 'axis_v')])
        local = (centers - grid['origin']) @ axes
        bounds = np.array([grid['bounds'][k] for k in ('u', 'h', 'v')])
        stats['camera_inside_grid_ratio'] = float(
            ((local >= bounds[:, 0]) & (local <= bounds[:, 1])).all(1).mean())
        stats['camera_height_median'] = float(np.median(local[:, 1]))
        results[name] = stats

    # グリッドの復元（原点・軸・軸順）の確認：不透明なガウシアン中心は占有ボクセルに集まるはず。
    grid = scene['grid']
    occupancy = np.load(scene['run'] / 'occupancy.npy')
    axes = np.column_stack([grid['axes'][k] for k in ('axis_u', 'up_axis', 'axis_v')])
    local = (xyz[pick] - grid['origin']) @ axes
    index = np.rint((local - grid['first_voxel_center']) / grid['voxel_size']).astype(np.int64)
    inside = ((index >= 0) & (index < occupancy.shape)).all(1)
    index = index[inside]
    grid_check = {
        'opaque_centers_in_grid_ratio': float(inside.mean()),
        'occupied_ratio_at_opaque_centers': float(occupancy[tuple(index.T)].mean()),
        'occupied_ratio_all_voxels': float(occupancy.mean()),
        'voxel_center_roundtrip_max_error': roundtrip_error(grid),
    }

    # 投影式の単独確認：COLMAP の疎点群は変換なしの保存姿勢と同じ枠にある。
    sparse = PlyData.read(str(scene['root'] / 'sparse_pc.ply'))['vertex'].data
    s_xyz = torch.from_numpy(np.column_stack([sparse[k] for k in 'xyz']).astype(np.float32)).to(device)
    s_rgb = torch.from_numpy(
        np.column_stack([sparse[k] for k in ('red', 'green', 'blue')]).astype(np.float32) / 255).to(device)
    sparse_stats = projection_stats(
        scene, s_xyz, s_rgb, camera_to_world(scene, chains['identity']), frame_ids, device)
    sparse_stats.pop('per_frame')

    return {
        'frames': frame_ids, 'sampled_opaque_gaussians': len(pick),
        'valid_normalized_radius': max_valid_radius(scene['transforms']),
        'candidates': results, 'grid_check': grid_check,
        'sparse_pc_with_saved_poses': sparse_stats,
    }


# ---------------------------------------------------------------- 特徴抽出

def voxel_centers(grid, flat_index, device):
    """軸順 [u,h,v] の平坦な添字に対するボクセル中心（PLY の枠）。"""
    _, nh, nv = grid['dimensions']
    index = torch.stack([flat_index // (nh * nv), (flat_index // nv) % nh, flat_index % nv], 1)
    first = torch.tensor(grid['first_voxel_center'], dtype=torch.float64, device=device)
    local = first + grid['voxel_size'] * index.double()
    axes = torch.tensor([grid['axes'][k] for k in ('axis_u', 'up_axis', 'axis_v')],
                        dtype=torch.float64, device=device)  # 行が軸
    origin = torch.tensor(grid['origin'], dtype=torch.float64, device=device)
    return (origin + local @ axes).float()


def roundtrip_error(grid):
    """復元した中心をグリッド座標に戻したときのずれ（ボクセル単位）。"""
    total = int(np.prod(grid['dimensions']))
    flat = torch.arange(0, total, max(1, total // 1000))
    world = voxel_centers(grid, flat, 'cpu').numpy().astype(np.float64)
    axes = np.column_stack([grid['axes'][k] for k in ('axis_u', 'up_axis', 'axis_v')])
    index = ((world - grid['origin']) @ axes - grid['first_voxel_center']) / grid['voxel_size']
    expected = np.column_stack(np.unravel_index(flat.numpy(), grid['dimensions']))
    return float(np.abs(index - expected).max())


@torch.no_grad()
def extract_features(scene, chain_name, device, chunk=2_000_000):
    """(7,U,H,V) の float32。RGB(0〜1) の平均と標準偏差、投影できた視点数（生の件数）。

    遮蔽は判定しない。画像内に投影できた全視点を数える。視点 0 のボクセルはすべて 0。
    """
    t, grid = scene['transforms'], scene['grid']
    dims = grid['dimensions']
    total = int(np.prod(dims))
    c2w = camera_to_world(scene, candidate_chains(scene)[chain_name])
    r_max = max_valid_radius(t)
    sums = torch.zeros((total, 3), device=device)
    squares = torch.zeros((total, 3), device=device)
    count = torch.zeros(total, device=device)
    centers = voxel_centers(grid, torch.arange(total, device=device), device)
    for frame, pose in zip(t['frames'], c2w):
        image = torch.from_numpy(load_image(scene, frame).copy()).to(device)
        image = image.permute(2, 0, 1)[None].float() / 255
        w2c = world_to_camera(pose)
        for start in range(0, total, chunk):
            uv, _, valid = project(centers[start:start + chunk], w2c, t, r_max)
            index = valid.nonzero(as_tuple=True)[0]
            if not index.numel():
                continue
            rgb = sample_pixels(image, uv[index])
            index = index + start
            # 1 フレーム内で添字は重複しないので、加算の順序は結果に影響しない。
            sums[index] += rgb
            squares[index] += rgb * rgb
            count[index] += 1
    del centers
    divisor = count.clamp_min(1)[:, None]
    mean = sums.div_(divisor)
    std = squares.div_(divisor).sub_(mean * mean).clamp_min_(0).sqrt_()
    features = np.empty((7, *dims), dtype=np.float32)
    for c in range(3):
        features[c] = mean[:, c].reshape(dims).cpu().numpy()
        features[3 + c] = std[:, c].reshape(dims).cpu().numpy()
    features[6] = count.reshape(dims).cpu().numpy()
    return features


def open_features(cache_dir, name):
    """特徴をメモリマップで開き、(配列, 情報) を返す。全体は読み込まない。"""
    info = load_json(Path(cache_dir) / f'{name}_features.json')
    return np.load(Path(cache_dir) / f'{name}_features.npy', mmap_mode='r'), info


def normalize(patch, n_frames):
    """patch: 先頭軸がチャンネルの配列の写し。視点数と空き空間の証拠（free_count）をシーンの全フレーム数で割る。"""
    patch[6] /= n_frames
    patch[7] /= n_frames
    return patch


# ---------------------------------------------------------------- データセット

class PatchSampler:
    """学習シーンからパッチを切り出す（R2-3：アンカー付きサンプリング）。

    バッチの各要素にシーンを順番に割り当て（2 シーン・バッチ 8 なら 4 個ずつ）。
    各バッチで各シーンの最初の 1 パッチはアンカー付きとし、残りは開始位置を
    [0, 寸法 − patch] の一様乱数で選ぶ従来どおりのパッチとする。
    アンカー付きパッチは、そのシーンの占有ボクセルから一様に選んだアンカーを
    1 つ含むことが保証される：アンカーのパッチ内オフセットを各軸 [0, patch) の
    一様乱数で選び、開始位置 = アンカー − オフセット を [0, 寸法 − patch] に
    切り詰める（切り詰めてもアンカーはパッチ内に残る）。
    切り出したパッチごとに（シーン名、アンカー付きか、パッチ内占有率）を
    self.patch_stats へ記録する（学習条件には影響しない記録のみ）。
    """

    def __init__(self, scenes, cache_dir, patch, seed):
        self.patch = patch
        self.rng = np.random.default_rng(seed)
        self.items = []
        self.patch_stats = []
        for scene in scenes:
            features, info = open_features(cache_dir, scene['name'])
            target = np.load(scene['run'] / 'occupancy.npy', mmap_mode='r')
            if features.shape[1:] != target.shape or min(target.shape) < patch:
                raise ValueError(f"{scene['name']}: 特徴と正解の形状が不整合です")
            occupied = np.argwhere(np.asarray(target) > 0)
            if len(occupied) == 0:
                raise ValueError(f"{scene['name']}: 占有ボクセルがありません")
            self.items.append((features, target, info['frame_count'], occupied,
                               scene['name']))

    def _start(self, target, occupied, anchored):
        if not anchored:
            return [int(self.rng.integers(0, n - self.patch + 1)) for n in target.shape]
        anchor = occupied[int(self.rng.integers(0, len(occupied)))]
        start = []
        for axis, n in enumerate(target.shape):
            offset = int(self.rng.integers(0, self.patch))
            start.append(int(min(max(int(anchor[axis]) - offset, 0), n - self.patch)))
        return start

    def batch(self, size):
        inputs, targets = [], []
        for i in range(size):
            features, target, n_frames, occupied, name = self.items[i % len(self.items)]
            anchored = i < len(self.items)
            start = self._start(target, occupied, anchored)
            region = tuple(slice(s, s + self.patch) for s in start)
            inputs.append(normalize(np.array(features[(slice(None), *region)]), n_frames))
            patch_target = np.array(target[region], dtype=np.float32)
            targets.append(patch_target[None])
            self.patch_stats.append((name, anchored, float(patch_target.mean())))
        return torch.from_numpy(np.stack(inputs)), torch.from_numpy(np.stack(targets))


# ---------------------------------------------------------------- モデル

def block(inputs, outputs):
    return nn.Sequential(
        nn.Conv3d(inputs, outputs, 3, padding=1, bias=False), nn.GroupNorm(8, outputs), nn.SiLU(),
        nn.Conv3d(outputs, outputs, 3, padding=1, bias=False), nn.GroupNorm(8, outputs), nn.SiLU(),
    )


class OccupancyUNet(nn.Module):
    """3 段（2 回の 1/2 縮小）の小型 3D U-Net。出力はロジット。"""

    def __init__(self, in_channels=len(CHANNELS), base=24):
        super().__init__()
        self.enc1 = block(in_channels, base)
        self.enc2 = block(base, base * 2)
        self.bottom = block(base * 2, base * 4)
        self.up2 = nn.ConvTranspose3d(base * 4, base * 2, 2, stride=2)
        self.dec2 = block(base * 4, base * 2)
        self.up1 = nn.ConvTranspose3d(base * 2, base, 2, stride=2)
        self.dec1 = block(base * 2, base)
        self.head = nn.Conv3d(base, 1, 1)

    def forward(self, x):
        e1 = self.enc1(x)
        e2 = self.enc2(F.max_pool3d(e1, 2))
        b = self.bottom(F.max_pool3d(e2, 2))
        d2 = self.dec2(torch.cat([self.up2(b), e2], 1))
        d1 = self.dec1(torch.cat([self.up1(d2), e1], 1))
        return self.head(d1)


def count_parameters(model):
    return sum(p.numel() for p in model.parameters())


# ---------------------------------------------------------------- 全グリッド推論

def window_starts(length, window, stride):
    if length < window:
        raise ValueError(f'グリッドの辺 {length} が窓 {window} より小さい')
    starts = list(range(0, length - window + 1, stride))
    if starts[-1] != length - window:
        starts.append(length - window)
    return starts


@torch.no_grad()
def predict_grid(model, features, n_frames, device, window=32, stride=16, batch=16):
    """窓を重ねて推論し、重なりの確率を等しい重みで平均した (U,H,V) の float32 を返す。"""
    model.eval()
    shape = features.shape[1:]
    total = torch.zeros(shape, device=device)
    hits = torch.zeros(shape, device=device)
    origins = [(a, b, c) for a in window_starts(shape[0], window, stride)
               for b in window_starts(shape[1], window, stride)
               for c in window_starts(shape[2], window, stride)]
    for i in range(0, len(origins), batch):
        regions = [tuple(slice(s, s + window) for s in o) for o in origins[i:i + batch]]
        inputs = np.stack([normalize(np.array(features[(slice(None), *r)]), n_frames) for r in regions])
        probs = torch.sigmoid(model(torch.from_numpy(inputs).to(device)))[:, 0]
        for region, prob in zip(regions, probs):
            total[region] += prob
            hits[region] += 1
    return (total / hits).cpu().numpy().astype(np.float32), len(origins)
