#!/usr/bin/env python3
"""AC-F1-4 の判定: Unity の load_result 行と ros_topic_stats.py の JSON を突き合わせる。
1行目に PASS/FAIL、2行目以降に内訳。基準: 周期は目標の ±5%（ROS 側で観測した平均レート）、欠落 <= 0.5%（NFR-F1-3, 暫定）
"""
import json, re, sys
line = open(sys.argv[1]).read().strip()
kv = dict(re.findall(r"(\w+)=([-\w.]+)", line))
ros = json.load(open(sys.argv[2]))["topics"]
targets = {"/clock": ("sent_clock", 200.0), "/imu": ("sent_imu", 100.0), "/joint_states": ("sent_joint_states", 100.0)}
ok, notes = bool(kv), []
for topic, (key, hz) in targets.items():
    sent = int(kv.get(key, 0)); got = ros.get(topic, {}).get("count", 0)
    rate = ros.get(topic, {}).get("rate_hz_active") or 0.0
    loss = 100.0 * (1 - got / sent) if sent else 100.0
    good = sent > 0 and loss <= 0.5 and abs(rate - hz) <= 0.05 * hz
    ok &= good
    notes.append("%s sent=%d recv=%d loss=%.2f%% rate=%.1fHz(target %d)%s" % (topic, sent, got, loss, rate, hz, "" if good else " NG"))
dur = float(kv.get("duration_s", 0) or 0)
for side in ("left", "right"):
    r = float(kv.get("rate_%s_hz" % side, 0) or 0)
    good = abs(r - 100.0) <= 5.0
    ok &= good
    notes.append("ROS->Unity %s rate=%.1fHz(target 100)%s" % (side, r, "" if good else " NG"))
print("PASS" if ok else "FAIL")
print("\n".join(notes))
