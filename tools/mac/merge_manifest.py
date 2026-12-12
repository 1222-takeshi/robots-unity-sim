#!/usr/bin/env python3
"""unity/Packages/manifest.json の dependencies に F1 用の固定版をマージする。
使い方: merge_manifest.py <manifest.json> <fragment.json>
"""
import json, sys
m_path, f_path = sys.argv[1], sys.argv[2]
m = json.load(open(m_path))
frag = json.load(open(f_path))["dependencies"]
m.setdefault("dependencies", {}).update(frag)
json.dump(m, open(m_path, "w"), indent=2)
open(m_path, "a").write("\n")
for k, v in frag.items():
    print("%s = %s" % (k, v))
