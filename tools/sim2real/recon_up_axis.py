#!/usr/bin/env python3
"""recon_up_axis.py <ply_path> - 再構成の PLY の点分布から上向きと地面平面を推定して JSON を出す。

使い方:
    recon_up_axis.py <ply_path> [--declared-axis {x,y,z}] [--ground-percentile 5]
                     [--extent-percentile 1] [--out <json_path>]

    --declared-axis      公称の上向き軸。省略時はヘッダのコメント `Vertical Axis: x|y|z` を使う。
                         コメントが無い PLY では指定が必須。両方あって異なる場合は指定を優先する

    --ground-percentile  地面の高さに使う、上向き方向の射影のパーセンタイル（0〜100）
    --extent-percentile  水平方向の範囲を決めるときに両端から切るパーセンタイル（0 以上 50 未満）
    --out                出力先。省略時は標準出力

入力は binary_little_endian の PLY だけで、vertex が最初の element、
その property がすべて float であること。座標は PLY のまま扱う（軸変換しない）。
標準ライブラリだけで動く。
"""
import argparse
import array
import json
import math
import re
import sys

AXES = {'x': (1.0, 0.0, 0.0), 'y': (0.0, 1.0, 0.0), 'z': (0.0, 0.0, 1.0)}


class PlyError(Exception):
    pass


def read_header(f):
    """ヘッダを読み、(頂点数, property 名の一覧, コメントの公称の上向き軸) を返す。

    コメントが無い場合の公称軸は None。
    """
    if f.readline().strip() != b'ply':
        raise PlyError('PLY ではありません')
    fmt, count, names, declared = None, None, [], None
    element, elements = None, 0
    while True:
        line = f.readline()
        if not line:
            raise PlyError('end_header がありません')
        text = line.decode('ascii', errors='replace').strip()
        words = text.split()
        if not words:
            continue
        if words[0] == 'end_header':
            break
        if words[0] == 'format':
            fmt = words[1] if len(words) > 1 else None
        elif words[0] == 'comment':
            m = re.search(r'vertical axis\s*:\s*([xyz])\b', text, re.IGNORECASE)
            if m:
                declared = m.group(1).lower()
        elif words[0] == 'element':
            if len(words) != 3:
                raise PlyError('element の行を解釈できません: ' + text)
            element = words[1]
            elements += 1
            if element == 'vertex':
                # 前に別の element があると頂点データの開始位置が分からない
                if elements != 1:
                    raise PlyError('vertex が最初の element ではありません')
                count = int(words[2])
        elif words[0] == 'property' and element == 'vertex':
            if len(words) != 3 or words[1] not in ('float', 'float32'):
                raise PlyError('float でない property があります: ' + text)
            names.append(words[2])
    if fmt != 'binary_little_endian':
        raise PlyError(f'binary_little_endian だけに対応しています（format: {fmt}）')
    if count is None:
        raise PlyError('element vertex がありません')
    if count < 3:
        raise PlyError(f'頂点が少なすぎます: {count}')
    for axis in AXES:
        if axis not in names:
            raise PlyError(f'property {axis} がありません')
    return count, names, declared


def read_ply(path):
    """(x の列, y の列, z の列, コメントの公称の上向き軸または None) を返す。"""
    with open(path, 'rb') as f:
        count, names, declared = read_header(f)
        values = array.array('f')
        size = count * len(names) * values.itemsize
        data = f.read(size)
    if len(data) != size:
        raise PlyError(f'頂点データが足りません（{len(data)} / {size} バイト）')
    values.frombytes(data)
    if sys.byteorder == 'big':
        values.byteswap()
    columns = [values[names.index(axis)::len(names)] for axis in AXES]
    if not all(all(map(math.isfinite, c)) for c in columns):
        raise PlyError('x/y/z に有限でない値があります')
    return columns[0], columns[1], columns[2], declared


def dot(a, b):
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def cross(a, b):
    return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]


def normalize(a):
    n = math.sqrt(dot(a, a))
    return [v / n for v in a]


def jacobi_eigen(matrix):
    """対称 3x3 行列の固有値と固有ベクトルを Jacobi 法で求め、固有値の昇順で返す。"""
    a = [row[:] for row in matrix]
    v = [[1.0 if i == j else 0.0 for j in range(3)] for i in range(3)]
    scale = max(abs(a[i][j]) for i in range(3) for j in range(3))
    for _ in range(100):
        # 絶対値が最大の非対角成分を回転で消す
        p, q = max(((0, 1), (0, 2), (1, 2)), key=lambda ij: abs(a[ij[0]][ij[1]]))
        if abs(a[p][q]) <= scale * 1e-15:
            break
        theta = (a[q][q] - a[p][p]) / (2.0 * a[p][q])
        t = math.copysign(1.0, theta) / (abs(theta) + math.hypot(theta, 1.0))
        c = 1.0 / math.hypot(t, 1.0)
        s = t * c
        for k in range(3):   # A <- A J
            akp, akq = a[k][p], a[k][q]
            a[k][p], a[k][q] = c * akp - s * akq, s * akp + c * akq
        for k in range(3):   # A <- J^T A
            apk, aqk = a[p][k], a[q][k]
            a[p][k], a[q][k] = c * apk - s * aqk, s * apk + c * aqk
        for k in range(3):   # V <- V J
            vkp, vkq = v[k][p], v[k][q]
            v[k][p], v[k][q] = c * vkp - s * vkq, s * vkp + c * vkq
    order = sorted(range(3), key=lambda i: a[i][i])
    return [a[i][i] for i in order], [normalize([v[k][i] for k in range(3)]) for i in order]


def percentile(ordered, p):
    """昇順に並んだ列の p パーセンタイル（最も近いインデックスの値）。"""
    return ordered[int(round(p / 100.0 * (len(ordered) - 1)))]


def estimate(xs, ys, zs, declared, declared_source, ground_percentile, extent_percentile):
    n = len(xs)
    mean = [math.fsum(c) / n for c in (xs, ys, zs)]
    mx, my, mz = mean
    sxx = syy = szz = sxy = sxz = syz = 0.0
    for x, y, z in zip(xs, ys, zs):
        dx, dy, dz = x - mx, y - my, z - mz
        sxx += dx * dx
        syy += dy * dy
        szz += dz * dz
        sxy += dx * dy
        sxz += dx * dz
        syz += dy * dz
    cov = [[sxx / n, sxy / n, sxz / n], [sxy / n, syy / n, syz / n], [sxz / n, syz / n, szz / n]]
    eigenvalues, vectors = jacobi_eigen(cov)

    # 最も平たい方向を上向きとし、公称の上向き軸の側へ向ける
    up = vectors[0]
    declared_axis = AXES[declared]
    if dot(up, declared_axis) < 0:
        up = [-v for v in up]
    angle = math.degrees(math.acos(max(-1.0, min(1.0, dot(up, declared_axis)))))

    ux, uy, uz = up
    heights = sorted(x * ux + y * uy + z * uz for x, y, z in zip(xs, ys, zs))
    ground_offset = percentile(heights, ground_percentile)
    shift = ground_offset - dot(mean, up)
    center = [m + u * shift for m, u in zip(mean, up)]

    axis_u = vectors[2]
    # 固有ベクトルの符号は定まらないので、絶対値が最大の成分を正にそろえる
    if max(axis_u, key=abs) < 0:
        axis_u = [-v for v in axis_u]
    axis_v = normalize(cross(axis_u, up))

    def extent(axis):
        ax, ay, az = axis
        offset = dot(center, axis)
        ordered = sorted(x * ax + y * ay + z * az - offset for x, y, z in zip(xs, ys, zs))
        return [percentile(ordered, extent_percentile), percentile(ordered, 100.0 - extent_percentile)]

    # キーの名前と構造は Unity 側（ReconEnvironmentSetup の JsonUtility）と合わせる
    return {
        'splat_count': n,
        'eigenvalues': eigenvalues,
        'up_axis': up,
        'declared_vertical_axis': declared,
        'declared_axis_source': declared_source,
        'angle_to_declared_deg': angle,
        'ground_offset': ground_offset,
        'ground_center': center,
        'axis_u': axis_u,
        'axis_v': axis_v,
        'range_u': extent(axis_u),
        'range_v': extent(axis_v),
        'ground_percentile': ground_percentile,
        'extent_percentile': extent_percentile,
    }


def decide_declared_axis(option, header):
    """--declared-axis の値とコメントの値から、(公称の上向き軸, 出どころ) を決める。"""
    if option:
        if header and header != option:
            print(f'recon_up_axis: 警告: ヘッダの Vertical Axis（{header}）と --declared-axis（{option}）が'
                  '異なるため、--declared-axis を使います', file=sys.stderr)
        return option, 'option'
    if header:
        return header, 'header'
    raise PlyError('ヘッダに Vertical Axis のコメントが無いため公称軸が分かりません。'
                   '--declared-axis で公称軸を明示指定してください')


def main():
    parser = argparse.ArgumentParser(description='PLY の点分布から上向きと地面平面を推定する')
    parser.add_argument('ply_path')
    parser.add_argument('--declared-axis', choices=list(AXES),
                        help='公称の上向き軸。ヘッダに Vertical Axis のコメントが無い PLY では必須')
    parser.add_argument('--ground-percentile', type=float, default=5.0)
    parser.add_argument('--extent-percentile', type=float, default=1.0)
    parser.add_argument('--out', help='出力先の JSON。省略時は標準出力')
    args = parser.parse_args()
    if not 0.0 <= args.ground_percentile <= 100.0:
        parser.error('--ground-percentile は 0〜100 で指定してください')
    if not 0.0 <= args.extent_percentile < 50.0:
        parser.error('--extent-percentile は 0 以上 50 未満で指定してください')

    try:
        xs, ys, zs, header_axis = read_ply(args.ply_path)
        declared, source = decide_declared_axis(args.declared_axis, header_axis)
        result = estimate(xs, ys, zs, declared, source, args.ground_percentile, args.extent_percentile)
        text = json.dumps(result, indent=2) + '\n'
        if args.out:
            with open(args.out, 'w', encoding='utf-8') as f:
                f.write(text)
        else:
            sys.stdout.write(text)
    except (OSError, PlyError, ValueError) as e:
        print(f'recon_up_axis: {e}', file=sys.stderr)
        return 1
    return 0


if __name__ == '__main__':
    sys.exit(main())
