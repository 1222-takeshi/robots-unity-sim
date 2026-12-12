#!/usr/bin/env python3
"""3DGS の PLY を真上から正射影でレンダリングする（占有グリッドの確認用）。

学習試行の CUDA 対応 venv で動かす。torch・gsplat・plyfile・numpy・Pillow が必要。
"""
import argparse
import json
from math import ceil, isqrt
from pathlib import Path

import numpy as np
from PIL import Image
from plyfile import PlyData
import torch
from gsplat import rasterization

from make_occupancy_gt import columns, read_frame


@torch.inference_mode()
def render(vertices, frame, max_size):
    origin, axes = read_frame(frame)
    u, up, v = axes.T
    bounds = np.asarray([frame['range_u'], frame['range_v']], dtype=np.float64)
    span = np.diff(bounds, axis=1).ravel()
    if not np.isfinite(span).all() or np.any(span <= 0):
        raise ValueError('水平範囲が退化しています')
    pixels_per_unit = max_size / span.max()
    width, height = (min(max_size, ceil(n)) for n in span * pixels_per_unit)
    mid_u, mid_v = bounds.mean(axis=1)

    centers = columns(vertices, ('x', 'y', 'z'))
    elevations = (centers - origin) @ up
    # 視点は地面中心の真上に置き、主点の移動で水平範囲の中央を写す。
    margin = span.max()
    camera_h = max(0, elevations.max()) + margin
    eye = origin + camera_h * up
    # gsplat のカメラ座標（右・下・前）を右手系にそろえる。
    sign = 1 if np.dot(np.cross(u, -v), -up) > 0 else -1
    view = np.eye(4)
    view[:3, :3] = [sign * u, -v, -up]
    view[:3, 3] = -view[:3, :3] @ eye
    intrinsics = [
        [pixels_per_unit, 0, width / 2 - sign * pixels_per_unit * mid_u],
        [0, pixels_per_unit, height / 2 + pixels_per_unit * mid_v],
        [0, 0, 1],
    ]

    def cuda(values):
        return torch.as_tensor(values, dtype=torch.float32, device='cuda')

    dc = columns(vertices, [f'f_dc_{i}' for i in range(3)])[:, None, :]
    rest_names = sorted((name for name in vertices.dtype.names if name.startswith('f_rest_')),
                        key=lambda name: int(name.rsplit('_', 1)[1]))
    bases = 1 + len(rest_names) // 3
    if len(rest_names) % 3 or isqrt(bases)**2 != bases:
        raise ValueError('球面調和係数の列数が不正です')
    colors = dc
    if rest_names:
        rest = columns(vertices, rest_names).reshape(len(vertices), 3, -1)
        colors = np.concatenate((dc, rest.transpose(0, 2, 1)), axis=1)
    quats = cuda(columns(vertices, [f'rot_{i}' for i in range(4)]))
    scales = cuda(columns(vertices, [f'scale_{i}' for i in range(3)]))
    rgb, _, _ = rasterization(
        cuda(centers), torch.nn.functional.normalize(quats), scales.exp(),
        cuda(vertices['opacity'].copy()).sigmoid(), cuda(colors),
        cuda(view)[None], cuda(intrinsics)[None], width, height,
        near_plane=margin / 2, far_plane=camera_h - elevations.min() + margin,
        camera_model='ortho', sh_degree=isqrt(bases) - 1,
    )
    pixels = (rgb[0].clamp(0, 1) * 255).round().byte().cpu().numpy()
    # 上向き推定の軸が要求する画像の向きに戻す。
    return Image.fromarray(pixels[:, ::sign])


def main():
    parser = argparse.ArgumentParser(description='3DGS を真上からレンダリングする')
    parser.add_argument('ply_path', type=Path)
    parser.add_argument('up_axis_json', type=Path)
    parser.add_argument('--out', type=Path, required=True, help='出力 PNG')
    parser.add_argument('--max-size', type=int, default=1024, help='画像の長辺のピクセル数')
    args = parser.parse_args()
    if args.max_size <= 0:
        parser.error('--max-size は正の整数で指定してください')
    try:
        frame = json.loads(args.up_axis_json.read_bytes())
        vertices = PlyData.read(args.ply_path)['vertex'].data
        render(vertices, frame, args.max_size).save(args.out)
    except (OSError, ValueError, KeyError, RuntimeError) as exc:
        parser.exit(1, f'render_splat_topdown: {exc}\n')


if __name__ == '__main__':
    main()
