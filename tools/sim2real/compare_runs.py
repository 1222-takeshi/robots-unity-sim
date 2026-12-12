#!/usr/bin/env python3
"""元記録と再生記録を照合し、差分を記録する。

使い方:
    compare_runs.py <run_dir_a> <run_dir_b> [--out <出力ディレクトリ>]

省略時の出力先は eval/compare/<run_id_a>__<run_id_b>/。
新規ディレクトリに compare.json と summary.md を書き、要約を標準出力にも出す。
"""
import argparse
from bisect import bisect_left, bisect_right
from collections import defaultdict
from dataclasses import dataclass, field
import json
import math
from pathlib import Path
import sys


NS_PER_SECOND = 1_000_000_000


@dataclass
class Run:
    run_id: str
    directory: Path
    bag_directory: Path
    odom: list
    joints: dict
    truth: list = field(default_factory=list)


def wrap_yaw(angle):
    return math.remainder(angle, math.tau)


def relative_odom(samples):
    """(stamp_ns, x, y, yaw) を (相対 ns, (相対 x, 相対 y, unwrap 済み yaw)) にする。"""
    origin, x0, y0, yaw0 = samples[0]
    c, s = math.cos(yaw0), math.sin(yaw0)
    ordered = sorted(samples, key=lambda sample: sample[0])
    previous_yaw = ordered[0][3]
    yaw_relative = 0.0
    result = []
    for stamp, x, y, yaw in ordered:
        dx, dy = x - x0, y - y0
        yaw_relative += wrap_yaw(yaw - previous_yaw)
        previous_yaw = yaw
        result.append((stamp - origin, (c * dx + s * dy, -s * dx + c * dy, yaw_relative)))
    yaw_origin = next(yaw for t, (_, _, yaw) in result if t == 0)
    return [(t, (x, y, yaw - yaw_origin)) for t, (x, y, yaw) in result]


def aligned_samples(a, b):
    """A の時刻を基準として、B の範囲内の (時刻, A の値, B の値) を返す。"""
    times = [t for t, _ in b]
    occurrences = defaultdict(int)
    for t, values_a in a:
        if not times or t < times[0] or t > times[-1]:
            continue
        i = bisect_left(times, t)
        if times[i] == t:
            # 同一 stamp 内では記録順の出現番号を対応させる。
            last = bisect_right(times, t, lo=i) - 1
            yield t, values_a, b[min(i + occurrences[t], last)][1]
            occurrences[t] += 1
            continue
        weight = (t - times[i - 1]) / (times[i] - times[i - 1])
        values_b = tuple(left + weight * (right - left)
                         for left, right in zip(b[i - 1][1], b[i][1]))
        yield t, values_a, values_b


def statistics(deviations):
    if not deviations:
        return dict(mean=None, max=None, rmse=None)
    count = len(deviations)
    return dict(mean=math.fsum(deviations) / count, max=max(deviations),
                rmse=math.sqrt(math.fsum(d * d for d in deviations) / count))


def deviation_stats(aligned):
    """対応づけ済みの (時刻, A の値, B の値) からずれの統計を作る（odom 節と同じ形）。"""
    distances = [math.hypot(bx - ax, by - ay)
                 for _, (ax, ay, _), (bx, by, _) in aligned]
    return {
        'samples_compared': len(aligned),
        'interval_s': [aligned[i][0] / NS_PER_SECOND for i in (0, -1)] if aligned else None,
        'position_deviation_m': statistics(distances),
        'final_position_deviation_m': distances[-1] if aligned else None,
        'final_yaw_deviation_rad': wrap_yaw(aligned[-1][2][2] - aligned[-1][1][2])
        if aligned else None,
    }


def compare_odom(a, b):
    return deviation_stats(list(aligned_samples(relative_odom(a), relative_odom(b))))


def truth_series(samples):
    """(stamp_ns, x, y, yaw) を (先頭 stamp からの相対 ns, (x, y, unwrap 済み yaw)) にする。

    truth は map フレームの絶対値で両 run が同じフレームを共有するため、
    /odom の照合で使う原点正規化（relative_odom）は適用しない。
    """
    origin = samples[0][0]
    ordered = sorted(samples, key=lambda sample: sample[0])
    previous_yaw = ordered[0][3]
    yaw_unwrapped = ordered[0][3]
    result = []
    for stamp, x, y, yaw in ordered:
        yaw_unwrapped += wrap_yaw(yaw - previous_yaw)
        previous_yaw = yaw
        result.append((stamp - origin, (x, y, yaw_unwrapped)))
    return result


def compare_odom_truth(run):
    """同じ run の /odom と真値のずれ。フレームが違うため、各系列を自身の先頭姿勢基準に
    直してから対応づける（原点の差は含めない、推定の軌跡としてのずれ）。"""
    if len({sample[0] for sample in run.truth}) <= 1:
        return None
    aligned = list(aligned_samples(relative_odom(run.odom), relative_odom(run.truth)))
    return deviation_stats(aligned)


def compare_truth(a, b):
    """真値（/sim/truth）同士の照合と、各 run の /odom 対真値のずれを返す。

    真値は読み値の提示のみで、/odom 側の判定（stamp_axis と終了コード）には使わない。
    """
    section = {'available': bool(a.truth and b.truth)}
    if not section['available']:
        lacking = [run.run_id for run in (a, b) if not run.truth]
        section['reason'] = f'/sim/truth が無い run がある: {", ".join(lacking)}'
    elif (len({sample[0] for sample in a.truth}) <= 1
          or len({sample[0] for sample in b.truth}) <= 1):
        section['comparable'] = False
        section['reason'] = '真値の stamp 軸が縮退している（相異なる stamp が1つ以下）'
    else:
        section['comparable'] = True
        section.update(deviation_stats(list(aligned_samples(truth_series(a.truth),
                                                            truth_series(b.truth)))))
    section['odom_vs_truth'] = {'a': compare_odom_truth(a), 'b': compare_odom_truth(b)}
    return section


def relative_joint(samples, origin):
    initial = samples[0][1]
    ordered = sorted(samples, key=lambda sample: sample[0])
    return [(stamp - origin, (position - initial,)) for stamp, position in ordered]


def compare_joints(a, b):
    return {
        name: statistics([
            abs(pb - pa)
            for _, (pa,), (pb,) in aligned_samples(
                relative_joint(a.joints[name], a.odom[0][0]),
                relative_joint(b.joints[name], b.odom[0][0]))
        ])
        for name in sorted(a.joints.keys() & b.joints.keys())
    }


def stamp_ns(stamp):
    return stamp.sec * NS_PER_SECOND + stamp.nanosec


def read_run(directory):
    sys.path.insert(0, str(Path(__file__).resolve().parents[2]
                           / 'ros2_ws/src/sim2real_bringup'))
    from sim2real_bringup.bag_io import read_messages

    with (directory / 'meta.json').open(encoding='utf-8') as f:
        meta = json.load(f)
    bag = meta.get('bag', {})
    bag_directory = (directory / bag.get('path', 'bag')).resolve()
    odom = []
    truth = []
    joints = defaultdict(list)
    for topic, _, msg in read_messages(str(bag_directory),
                                        storage_id=bag.get('storage_id', 'mcap')):
        if topic == '/odom':
            p, q = msg.pose.pose.position, msg.pose.pose.orientation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y**2 + q.z**2))
            odom.append((stamp_ns(msg.header.stamp), p.x, p.y, yaw))
        elif topic == '/sim/truth':
            p, q = msg.pose.position, msg.pose.orientation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y**2 + q.z**2))
            truth.append((stamp_ns(msg.header.stamp), p.x, p.y, yaw))
        elif topic == '/joint_states':
            t = stamp_ns(msg.header.stamp)
            for name, position in zip(msg.name, msg.position):
                joints[name].append((t, position))
    if not odom:
        raise ValueError(f'{directory} に /odom のメッセージがありません')

    return Run(meta['run_id'], directory.resolve(), bag_directory, odom, dict(joints), truth)


def stamp_axis(samples):
    """/odom の件数、相異なる stamp 数、stamp の幅を返す。"""
    stamps = {sample[0] for sample in samples}
    return {
        'samples': len(samples),
        'distinct_stamps': len(stamps),
        'span_s': (max(stamps) - min(stamps)) / NS_PER_SECOND,
    }


def build_result(a, b):
    """stamp 軸の照合可否を判定し、結果を組み立てる。"""
    axis_a, axis_b = stamp_axis(a.odom), stamp_axis(b.odom)
    comparable = axis_a['distinct_stamps'] > 1 and axis_b['distinct_stamps'] > 1
    return {
        'run_a': {'run_id': a.run_id, 'dir': str(a.directory)},
        'run_b': {'run_id': b.run_id, 'dir': str(b.directory)},
        'stamp_axis': {'a': axis_a, 'b': axis_b, 'comparable': comparable},
        'odom': compare_odom(a.odom, b.odom) if comparable else None,
        'joint_states': compare_joints(a, b) if comparable else {},
        'truth': compare_truth(a, b),
    }


def truth_summary_lines(result):
    truth = result['truth']
    lines = ['', '## 真値照合', '']
    if not truth['available']:
        lines.append(f'- 真値照合なし（{truth["reason"]}）')
    elif not truth['comparable']:
        lines.append(f'- 真値の照合不可（{truth["reason"]}）')
    else:
        lines.append(f'- 比較サンプル数 {truth["samples_compared"]}')
        lines.append(f'- 比較区間 [s] {json.dumps(truth["interval_s"])}')
        for label, key in [('位置ずれの統計 [m]', 'position_deviation_m'),
                           ('終端位置ずれ [m]', 'final_position_deviation_m'),
                           ('終端 yaw ずれ [rad]', 'final_yaw_deviation_rad')]:
            lines.append(f'- {label} {json.dumps(truth[key])}')
    for key, label in [('a', '元記録'), ('b', '再生記録')]:
        stats = truth['odom_vs_truth'][key]
        if stats is not None:
            lines.append(
                f'- {label}の /odom 対真値: 比較サンプル数 {stats["samples_compared"]}、'
                f'位置ずれの統計 [m] {json.dumps(stats["position_deviation_m"])}、'
                f'終端位置ずれ [m] {json.dumps(stats["final_position_deviation_m"])}')
    return lines


def summary(result):
    a, b, odom = (result[key] for key in ('run_a', 'run_b', 'odom'))
    lines = ['# 記録の照合結果', '', f'元記録 **{a["run_id"]}** / 再生記録 **{b["run_id"]}**', '']
    if not result['stamp_axis']['comparable']:
        lines.extend(['## stamp 基準の照合不可', ''])
        for key, label, run in [('a', '元記録', a), ('b', '再生記録', b)]:
            axis = result['stamp_axis'][key]
            if axis['distinct_stamps'] == 1:
                lines.append(
                    f'- {label} **{run["run_id"]}** は単一 stamp'
                    f'（/odom {axis["samples"]} 件、相異なる stamp 数 '
                    f'{axis["distinct_stamps"]}、span {axis["span_s"]} s）'
                )
        lines.extend(truth_summary_lines(result))
        return '\n'.join(lines) + '\n'
    lines.extend([f'- 比較サンプル数 {odom["samples_compared"]}',
                  f'- 比較区間 [s] {json.dumps(odom["interval_s"])}'])
    for label, key in [('位置ずれの統計 [m]', 'position_deviation_m'),
                       ('終端位置ずれ [m]', 'final_position_deviation_m'),
                       ('終端 yaw ずれ [rad]', 'final_yaw_deviation_rad')]:
        lines.append(f'- {label} {json.dumps(odom[key])}')
    if result['joint_states']:
        lines.extend(['', '## 関節 position のずれ', ''])
        lines.extend(f'- {name} {json.dumps(stats)}'
                     for name, stats in result['joint_states'].items())
    lines.extend(truth_summary_lines(result))
    lines.extend(['', '差分は照合の記録値です。'])
    return '\n'.join(lines) + '\n'


def main():
    parser = argparse.ArgumentParser(description='元記録と再生記録の差分を記録する')
    parser.add_argument('run_dir_a', type=Path)
    parser.add_argument('run_dir_b', type=Path)
    parser.add_argument('--out', type=Path)
    args = parser.parse_args()
    try:
        a, b = read_run(args.run_dir_a), read_run(args.run_dir_b)
        out = args.out or Path('eval/compare') / f'{a.run_id}__{b.run_id}'
        input_directories = (a.directory, b.directory, a.bag_directory, b.bag_directory)
        if any(out.resolve().is_relative_to(directory) for directory in input_directories):
            raise ValueError(f'出力先が入力 run の中にあります: {out}')
        result = build_result(a, b)
        output_json = json.dumps(result, ensure_ascii=False, indent=2, allow_nan=False) + '\n'
        output_summary = summary(result)
        out.mkdir(parents=True)
        (out / 'compare.json').write_text(output_json, encoding='utf-8')
        (out / 'summary.md').write_text(output_summary, encoding='utf-8')
    except (OSError, ValueError, KeyError, RuntimeError, ImportError) as error:
        print(f'エラー: {error}', file=sys.stderr)
        return 1
    print(output_summary, end='')
    if not result['stamp_axis']['comparable']:
        print('警告: stamp 基準の照合不可', file=sys.stderr)
        return 2
    if not result['odom']['samples_compared']:
        print('警告: /odom に比較できるサンプルがありません', file=sys.stderr)
        return 2
    return 0


if __name__ == '__main__':
    sys.exit(main())
