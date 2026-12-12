#!/usr/bin/env python3
"""WheelDuck 統合シナリオの試行記録から読み値を再構成する（読み取り専用）。

使い方:
    analyze_wheelduck_cycle.py <試行記録ディレクトリ> [--out <出力ディレクトリ>]

試行記録ディレクトリ（eval/wheelduck-w2w3-run2 の形式）に置かれた
次のファイルを読み、サイクルの読み値を attempt 単位で抽出する。

    events[_attemptN].jsonl       attach / release イベント（Unity 系の値）
    timeseries[_attemptN].csv     試行ランナーの時系列（Unity 系、200 Hz）
    pick_results[_attemptN].json  試行ドライバの leg 記録（IK 誤差・静定）
    place_fix_results.json        継続（配置し直し）の記録
    carry_fix_results.json        継続（運搬から）の記録

出力は analysis.json と summary.md で、新規ディレクトリ
（省略時は <試行記録ディレクトリ>/analysis/）に書く。要約は標準出力にも出す。

読み値の定義は W2＋W3 の既存の読みをそのまま使う（新規の合否は作らない）。

    掴み読み: attach イベントの tcp_dist（既存の読みは 0.03 m 以内）
    最終位置: 静止後の対象物中心がトレイ footprint 内か
              （ROS 系で x 0.005〜0.105、y −0.05〜+0.05、W2＋W3 メモの記録）
    落下量:   解放時点の対象物中心高さ − 静止後の対象物中心高さ
    配置目標: 対象物中心でトレイ床上面 +0.025 m
              （トレイ床上面 z=0.0576、ドライバの release_center の定義）

座標変換は試行ドライバと同じ Unity→ROS 変換 v_ros = (z_u, -x_u, y_u)。
"""
import argparse
import csv
import json
import math
import re
import statistics
import sys
from pathlib import Path

# 既存の読み（W2＋W3 メモの記録値。新規の合否ではない）
GRASP_READ_LIMIT_M = 0.03
TRAY_FOOTPRINT = {"x": (0.005, 0.105), "y": (-0.05, 0.05)}
TRAY_FLOOR_TOP_Z = 0.0576
PLACE_TARGET_OBJ_Z = TRAY_FLOOR_TOP_Z + 0.025  # release_center の定義より（0.020 + RELEASE_DROP 0.005）
TRAY_CENTER_XY = (0.055, 0.0)


def unity_to_ros(v):
    """Unity 系ベクトルを ROS 系へ変換する（v_ros = (z_u, -x_u, y_u)）。"""
    return (v[2], -v[0], v[1])


def parse_detail_vec(detail, key):
    """events の detail 文字列から key=(x,y,z) 形式のベクトルを取り出す。"""
    for part in detail.split(" "):
        if part.startswith(key + "="):
            tup = part.split("=", 1)[1].strip("()").split(",")
            return tuple(float(x) for x in tup)
    return None


def parse_detail_scalar(detail, key):
    for part in detail.split(" "):
        if part.startswith(key + "="):
            return float(part.split("=", 1)[1])
    return None


def load_events(path):
    events = []
    with open(path) as f:
        for line in f:
            line = line.strip()
            if line:
                events.append(json.loads(line))
    return events


def load_timeseries(path):
    rows = []
    with open(path) as f:
        reader = csv.DictReader(f)
        for r in reader:
            rows.append({
                "t": float(r["sim_time"]),
                "obj_u": (float(r["obj_x"]), float(r["obj_y"]), float(r["obj_z"])),
                "attached": int(r["attached"]),
            })
    return rows


def settled_obj_position(rows, t_from):
    """t_from 以降の末尾区間の対象物中心（ROS 系）の中央値を静止位置とする。"""
    tail = [r for r in rows if r["t"] >= t_from]
    if not tail:
        return None
    window = tail[-400:]  # 200 Hz で末尾 2 秒分
    pos = [unity_to_ros(r["obj_u"]) for r in window]
    return tuple(statistics.median(c) for c in zip(*pos))


def analyze_attempt(events, rows):
    """1 attempt 分の events と timeseries から読み値を抽出する。"""
    out = {}
    attach = next((e for e in events if e.get("event") == "attach"), None)
    release = next((e for e in events if e.get("event") == "release"), None)
    if attach is not None:
        dist = parse_detail_scalar(attach.get("detail", ""), "tcp_dist")
        out["attach"] = {
            "t": attach.get("t"),
            "tcp_dist_m": dist,
            "within_existing_read_m": (
                None if dist is None else dist <= GRASP_READ_LIMIT_M),
        }
    if release is not None:
        obj_u = parse_detail_vec(release.get("detail", ""), "obj_world")
        if obj_u is not None:
            obj_ros = unity_to_ros(obj_u)
            rel = {"t": release.get("t"), "obj_center_ros": list(obj_ros)}
            final = settled_obj_position(rows, release.get("t", 0.0)) if rows else None
            if final is not None:
                rel["final_obj_center_ros"] = list(final)
                rel["drop_m"] = obj_ros[2] - final[2]
                rel["final_within_tray_footprint"] = (
                    TRAY_FOOTPRINT["x"][0] <= final[0] <= TRAY_FOOTPRINT["x"][1]
                    and TRAY_FOOTPRINT["y"][0] <= final[1] <= TRAY_FOOTPRINT["y"][1])
            out["release"] = rel
    return out


def analyze_pick_results(data):
    """試行ドライバの結果記録から leg の読み値と中断点を抽出する。"""
    legs = []
    for leg in data.get("legs", []):
        legs.append({
            "leg": leg.get("leg"),
            "mode": leg.get("mode"),
            "ik_pos_err_m": leg.get("ik_pos_err_m"),
            "settled": leg.get("settled"),
            "final_joint_err_rad": leg.get("final_joint_err_rad"),
        })
    interrupted = next((l["leg"] for l in legs if l.get("settled") is False), None)
    out = {"legs": legs, "interrupted_leg": interrupted}
    if "close" in data:
        out["close"] = data["close"]
    return out


def analyze_fix_results(data):
    """継続スクリプトの記録から配置到達と解放の高さを抽出する。"""
    out = {}
    at_release = data.get("at_release")
    if at_release and "obj" in at_release:
        obj = at_release["obj"]
        target = [TRAY_CENTER_XY[0], TRAY_CENTER_XY[1], PLACE_TARGET_OBJ_Z]
        out["at_release_obj_center_ros"] = obj
        out["place_target_obj_center_ros"] = target
        out["place_reach_err_m"] = [o - t for o, t in zip(obj, target)]
        out["place_reach_err_norm_m"] = math.sqrt(
            sum((o - t) ** 2 for o, t in zip(obj, target)))
    if "final" in data and "obj" in data["final"]:
        out["final_obj_center_ros"] = data["final"]["obj"]
    for key in ("ik_pos_err_m",):
        if key in data:
            out[key] = data[key]
    if "place_fix" in data:
        out["place_fix"] = data["place_fix"]
    if "legs_ok" in data:
        out["legs_ok"] = data["legs_ok"]
    return out


def discover(directory, stem):
    """stem[_attemptN].<ext> の形のファイルを attempt キー付きで集める。"""
    found = {}
    pattern = re.compile(rf"^{re.escape(stem)}(?:_attempt(\d+))?\.(\w+)$")
    for path in sorted(Path(directory).iterdir()):
        m = pattern.match(path.name)
        if m:
            key = int(m.group(1)) if m.group(1) else "final"
            found[key] = path
    return found


def analyze_directory(directory):
    directory = Path(directory)
    events_map = discover(directory, "events")
    ts_map = discover(directory, "timeseries")
    pick_map = {k: p for k, p in discover(directory, "pick_results").items()}
    attempts = {}
    for key in sorted(set(events_map) | set(ts_map) | set(pick_map), key=str):
        entry = {}
        events = load_events(events_map[key]) if key in events_map else []
        rows = load_timeseries(ts_map[key]) if key in ts_map else []
        if events or rows:
            entry.update(analyze_attempt(events, rows))
        if key in pick_map:
            with open(pick_map[key]) as f:
                entry["pick"] = analyze_pick_results(json.load(f))
        attempts[str(key)] = entry
    fixes = {}
    for name in ("place_fix_results", "carry_fix_results"):
        path = directory / f"{name}.json"
        if path.exists():
            with open(path) as f:
                fixes[name] = analyze_fix_results(json.load(f))
    return {"attempts": attempts, "fixes": fixes}


def fmt_m(v):
    return "-" if v is None else f"{v * 1000:.1f} mm"


def render_summary(result):
    lines = ["# WheelDuck サイクル試行記録の読み値（再構成）", ""]
    lines.append("既存の読み: 掴みは tcp_dist 0.03 m 以内、最終位置はトレイ footprint 内。")
    lines.append("新規の合否は作っていない（読み値の提示のみ）。")
    lines.append("")
    for key, entry in result["attempts"].items():
        lines.append(f"## attempt {key}")
        att = entry.get("attach")
        if att:
            within = att.get("within_existing_read_m")
            note = "" if within is None else ("（既存の読みの内側）" if within else "（既存の読みの外側）")
            lines.append(f"- 接続: t={att['t']}、tcp_dist={fmt_m(att['tcp_dist_m'])}{note}")
        pick = entry.get("pick")
        if pick:
            for leg in pick["legs"]:
                lines.append(
                    f"- leg {leg['leg']} (mode={leg['mode']}): "
                    f"IK位置誤差={fmt_m(leg['ik_pos_err_m'])}、"
                    f"静定={'成立' if leg['settled'] else '未達' if leg['settled'] is False else '-'}、"
                    f"最終関節誤差={leg['final_joint_err_rad']}")
            if pick.get("interrupted_leg"):
                lines.append(f"- 中断点: leg {pick['interrupted_leg']}（静定未達）")
        rel = entry.get("release")
        if rel:
            lines.append(f"- 解放: t={rel['t']}、解放時点の対象物中心高さ="
                         f"{fmt_m(rel['obj_center_ros'][2])}")
            if "drop_m" in rel:
                lines.append(f"- 落下量: {fmt_m(rel['drop_m'])}、最終位置="
                             f"{[round(v, 4) for v in rel['final_obj_center_ros']]}"
                             f"（トレイ内: {rel['final_within_tray_footprint']}）")
        lines.append("")
    for name, fix in result["fixes"].items():
        lines.append(f"## 継続記録 {name}")
        if "place_reach_err_m" in fix:
            lines.append(f"- 解放動作開始前の対象物中心: {fix['at_release_obj_center_ros']}")
            lines.append(f"- 配置目標との差: {[round(v, 4) for v in fix['place_reach_err_m']]}"
                         f"（ノルム {fmt_m(fix['place_reach_err_norm_m'])}）")
        if "legs_ok" in fix:
            lines.append(f"- 継続側 leg の成否: {fix['legs_ok']}")
        if "final_obj_center_ros" in fix:
            lines.append(f"- 最終位置: {fix['final_obj_center_ros']}")
        lines.append("")
    return "\n".join(lines)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", help="試行記録ディレクトリ")
    parser.add_argument("--out", help="出力ディレクトリ（省略時は <directory>/analysis）")
    args = parser.parse_args()
    result = analyze_directory(args.directory)
    out_dir = Path(args.out) if args.out else Path(args.directory) / "analysis"
    out_dir.mkdir(parents=True, exist_ok=True)
    with open(out_dir / "analysis.json", "w") as f:
        json.dump(result, f, indent=2, ensure_ascii=False)
    summary = render_summary(result)
    with open(out_dir / "summary.md", "w") as f:
        f.write(summary)
    print(summary)
    return 0


if __name__ == "__main__":
    sys.exit(main())
