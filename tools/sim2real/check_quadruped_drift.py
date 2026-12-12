#!/usr/bin/env python3
"""quadruped プロファイルと mini-quadruped C++ 参照実装のドリフト検査。

使い方:
    check_quadruped_drift.py [--profile PATH] [--mini-quadruped DIR]

profiles/quadruped の値（m / SI）と、mini-quadruped 側の C++ 参照実装
（software/leg_ik.hpp、software/gait.hpp、
software/tools/stability_check.cpp。長さは mm）の値を突き合わせ、
ずれている項目があれば失敗する。mini-quadruped 側の check_params.py
（C++ ヘッダとファームウェアの写しの突き合わせ）と同じ流儀で、
どちらの値を「正」とするかは決めず、両側の値を並べて表示する
（設計メモ「4脚用・ヒューマノイド用シミュレーション土台の設計」§5.2 の
判断事項1が未決定のため、案A／案B のどちらでも使える形にする）。

検査対象は、C++ 参照実装側にも値がある項目だけにする:
  - 脚の幾何: legs.<leg>.geometry の l1_m / l2_m / elbow_sign（全脚）
  - 中立股高: body.neutral_hip_height_m
  - 股配置: body.hip_positions の front_x_m / rear_x_m / left_y_m /
    right_y_m
質量・drive・サーボ特性は C++ 側に対応値がない（プロファイル側の仮値）
ため対象外。歩容パラメータ（stride 等）はプロファイルに入れない決まり
（parameter_profiles.md §3.3）のため対象外。

終了コードは、ずれなしが 0、ずれありが 1、入力エラーが 2。
"""
import argparse
from pathlib import Path
import re
import sys

import yaml

REPO_ROOT = Path(__file__).resolve().parents[2]
DEFAULT_PROFILE = REPO_ROOT / 'profiles' / 'quadruped' / 'default.yaml'
DEFAULT_MINI_QUADRUPED = REPO_ROOT.parent / 'mini-quadruped'

LEGS = ('fl', 'fr', 'rl', 'rr')
# stability_check.cpp の hip_x / hip_y の並び（quadruped::Leg の定義順
# FL / FR / RL / RR）に対応する添字。
HIP_X_BY_LEG = {'fl': 0, 'fr': 1, 'rl': 2, 'rr': 3}
HIP_Y_BY_LEG = {'fl': 0, 'fr': 1, 'rl': 2, 'rr': 3}


def read_text(path):
    with open(path, encoding='utf-8') as f:
        return f.read()


def num(text, pattern):
    m = re.search(pattern, text)
    return float(m.group(1)) if m else None


def integer(text, pattern):
    m = re.search(pattern, text)
    return int(m.group(1)) if m else None


def arr(text, pattern):
    m = re.search(pattern, text)
    if not m:
        return None
    return [float(v) for v in m.group(1).split(',')]


def load_profile(path):
    """プロファイル YAML から ros__parameters の辞書を取り出す。"""
    with open(path, encoding='utf-8') as f:
        data = yaml.safe_load(f)
    if not isinstance(data, dict):
        raise ValueError('プロファイルの最上位はマップである必要があります')
    for value in data.values():
        if isinstance(value, dict) and 'ros__parameters' in value:
            return value['ros__parameters']
    raise ValueError('ros__parameters が見つかりません')


def profile_value(params, *keys):
    node = params
    for key in keys:
        if not isinstance(node, dict) or key not in node:
            return None
        node = node[key]
    return node


def mm_to_m(value):
    return None if value is None else value / 1000.0


class Checker:
    def __init__(self):
        self.failures = 0

    def check(self, label, profile, cpp, cpp_display):
        ok = profile is not None and cpp is not None and profile == cpp
        print(f"    {'OK' if ok else 'NG'}  {label}: "
              f'profile={profile} C++={cpp_display}')
        if not ok:
            self.failures += 1


def run(profile_path, mini_quadruped_dir):
    params = load_profile(profile_path)
    software = Path(mini_quadruped_dir) / 'software'
    leg_ik = read_text(software / 'leg_ik.hpp')
    gait = read_text(software / 'gait.hpp')
    stability = read_text(software / 'tools' / 'stability_check.cpp')

    l1_mm = num(leg_ik, r'l1 = ([\d.]+)')
    l2_mm = num(leg_ik, r'l2 = ([\d.]+)')
    elbow_leg_ik = integer(leg_ik, r'int elbow_sign = \+?(-?\d+)')
    elbow_gait = integer(gait, r'int elbow_sign = \+?(-?\d+)')
    hip_height_mm = num(gait, r'hip_height = ([\d.]+)')
    hip_x = arr(stability, r'hip_x\[4\] = \{([^}]+)\}')
    hip_y = arr(stability, r'hip_y\[4\] = \{([^}]+)\}')

    def hip_at(values, leg_index):
        if values is None or len(values) != 4:
            return None
        return values[leg_index]

    checker = Checker()
    for leg in LEGS:
        checker.check(
            f'legs.{leg}.geometry.l1_m',
            profile_value(params, 'legs', leg, 'geometry', 'l1_m'),
            mm_to_m(l1_mm), f'{l1_mm} mm (leg_ik.hpp l1)')
        checker.check(
            f'legs.{leg}.geometry.l2_m',
            profile_value(params, 'legs', leg, 'geometry', 'l2_m'),
            mm_to_m(l2_mm), f'{l2_mm} mm (leg_ik.hpp l2)')
        checker.check(
            f'legs.{leg}.geometry.elbow_sign',
            profile_value(params, 'legs', leg, 'geometry', 'elbow_sign'),
            elbow_gait, f'{elbow_gait} (gait.hpp GaitConfig)')
    # elbow_sign は C++ 側の2か所（leg_ik.hpp の既定引数と gait.hpp の
    # GaitConfig）にあるため、その2か所同士の整合も見る。
    ok = elbow_leg_ik is not None and elbow_leg_ik == elbow_gait
    print(f"    {'OK' if ok else 'NG'}  elbow_sign (C++ 内の整合): "
          f'leg_ik.hpp={elbow_leg_ik} gait.hpp={elbow_gait}')
    if not ok:
        checker.failures += 1
    checker.check(
        'body.neutral_hip_height_m',
        profile_value(params, 'body', 'neutral_hip_height_m'),
        mm_to_m(hip_height_mm), f'{hip_height_mm} mm (gait.hpp hip_height)')
    for key, values, index_by_leg in (
            ('front_x_m', hip_x, HIP_X_BY_LEG),
            ('rear_x_m', hip_x, HIP_X_BY_LEG),
            ('left_y_m', hip_y, HIP_Y_BY_LEG),
            ('right_y_m', hip_y, HIP_Y_BY_LEG)):
        legs = {'front_x_m': ('fl', 'fr'), 'rear_x_m': ('rl', 'rr'),
                'left_y_m': ('fl', 'rl'), 'right_y_m': ('fr', 'rr')}[key]
        source = 'hip_x' if values is hip_x else 'hip_y'
        for leg in legs:
            cpp_mm = hip_at(values, index_by_leg[leg])
            checker.check(
                f'body.hip_positions.{key} ({leg})',
                profile_value(params, 'body', 'hip_positions', key),
                mm_to_m(cpp_mm),
                f'{cpp_mm} mm (stability_check.cpp {source}[{leg}])')
    return checker.failures


def main(argv=None):
    parser = argparse.ArgumentParser(
        description='quadruped プロファイルと mini-quadruped C++ 参照実装の'
                    'ドリフト検査')
    parser.add_argument('--profile', type=Path, default=DEFAULT_PROFILE,
                        help='プロファイル YAML（既定: profiles/quadruped/'
                             'default.yaml）')
    parser.add_argument('--mini-quadruped', type=Path,
                        default=DEFAULT_MINI_QUADRUPED,
                        help='mini-quadruped リポジトリの置き場'
                             '（既定: リポジトリの隣）')
    args = parser.parse_args(argv)
    try:
        failures = run(args.profile, args.mini_quadruped)
    except (OSError, ValueError, yaml.YAMLError) as e:
        print(f'入力エラー: {e}', file=sys.stderr)
        return 2
    print(f"Result: {'ALL PASS' if failures == 0 else f'{failures} MISMATCHES'}")
    return 1 if failures else 0


if __name__ == '__main__':
    sys.exit(main())
