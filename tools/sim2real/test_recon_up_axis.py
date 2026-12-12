"""recon_up_axis.py の公称軸の決め方を、CLI を実行して確かめる。標準ライブラリと pytest だけで動く。"""
import json
import math
import random
import struct
import subprocess
import sys
from pathlib import Path

import pytest

TOOL = Path(__file__).resolve().parent / 'recon_up_axis.py'
# 平たい面の傾き。上向きの符号と向きが一意に分かるように、公称軸から少しずらす
SLOPES = (0.2, 0.1)


def write_ply(path, flat_axis, comment_axis=None):
    """flat_axis 方向に薄く、少し傾いた点群の PLY を書き、期待する上向きを返す。"""
    flat = 'xyz'.index(flat_axis)
    wide = [i for i in range(3) if i != flat]
    rng = random.Random(0)
    points = []
    for _ in range(2000):
        p = [0.0, 0.0, 0.0]
        p[wide[0]] = rng.uniform(-10.0, 10.0)
        p[wide[1]] = rng.uniform(-6.0, 6.0)
        p[flat] = SLOPES[0] * p[wide[0]] + SLOPES[1] * p[wide[1]] + rng.gauss(0.0, 0.1)
        points.append(p)

    header = ['ply', 'format binary_little_endian 1.0']
    if comment_axis:
        header.append(f'comment Vertical Axis: {comment_axis}')
    header += [f'element vertex {len(points)}',
               'property float x', 'property float y', 'property float z', 'end_header']
    body = b''.join(struct.pack('<3f', *p) for p in points)
    path.write_bytes(('\n'.join(header) + '\n').encode('ascii') + body)

    normal = [0.0, 0.0, 0.0]
    normal[flat] = 1.0
    normal[wide[0]], normal[wide[1]] = -SLOPES[0], -SLOPES[1]
    length = math.hypot(*normal)
    return [v / length for v in normal]


def run_tool(*args):
    return subprocess.run([sys.executable, '-B', str(TOOL), *map(str, args)],
                          capture_output=True, encoding='utf-8')


def check_result(proc, expected_up, axis, source):
    assert proc.returncode == 0, proc.stderr
    assert proc.stderr == ''
    result = json.loads(proc.stdout)
    assert result['declared_vertical_axis'] == axis
    assert result['declared_axis_source'] == source
    assert result['up_axis']['xyz'.index(axis)] > 0.0
    assert result['up_axis'] == pytest.approx(expected_up, abs=0.01)


def test_header_comment(tmp_path):
    ply = tmp_path / 'a.ply'
    expected = write_ply(ply, 'z', comment_axis='z')
    check_result(run_tool(ply), expected, 'z', 'header')


def test_option_without_header_comment(tmp_path):
    ply = tmp_path / 'b.ply'
    expected = write_ply(ply, 'z')
    check_result(run_tool(ply, '--declared-axis', 'z'), expected, 'z', 'option')


def test_error_without_header_comment_and_option(tmp_path):
    ply = tmp_path / 'c.ply'
    write_ply(ply, 'z')
    proc = run_tool(ply)
    assert proc.returncode == 1
    assert 'Vertical Axis' in proc.stderr
    assert '--declared-axis' in proc.stderr
    assert proc.stdout == ''


def test_header_comment_y(tmp_path):
    ply = tmp_path / 'd.ply'
    expected = write_ply(ply, 'y', comment_axis='y')
    check_result(run_tool(ply), expected, 'y', 'header')


def test_sign_is_flipped_toward_declared_axis(tmp_path):
    # 平たい方向が公称軸の近くだと、固有ベクトルは反転しなくても正側を向く。
    # 反転の処理が働くことを確かめるため、平たい方向がほぼ x の点群に公称軸 z を指定する
    ply = tmp_path / 'e.ply'
    normal = write_ply(ply, 'x')
    assert normal[0] > 0.0 > normal[2]
    check_result(run_tool(ply, '--declared-axis', 'z'), [-v for v in normal], 'z', 'option')
