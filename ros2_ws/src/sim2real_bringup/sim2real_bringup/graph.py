"""公開グラフの比較（ROS に依存しない）。R-01: mode 間で差が空であること。

グラフ（graph_probe が採る JSON）:
  topics      {name: type}
  qos         {name: ["reliability/durability", ...]}   publisher 側（重複を除いて昇順）。depth は discovery で観測できない（it_graph.sh の静的検査）
  services    {name: type}                                     node のパラメータ用サービスを除く
  frame_ids   {name: [frame_id, ...]}                          header.frame_id（/tf は parent->child）
許可リスト（modes_allowlist.yaml）に載せた項目だけ、その mode のグラフから外して比べる。
"""
import fnmatch
import re

import yaml

IGNORED_TOPICS = ('/rosout', '/parameter_events')
PARAM_SERVICE = re.compile(r'/(get_parameters|set_parameters|set_parameters_atomically|list_parameters|'
                           r'describe_parameters|get_parameter_types|get_type_description)$')
MAX_ALLOWLIST = 10


def load_allowlist(path):
    with open(path, 'r') as f:
        data = yaml.safe_load(f) or {}
    items = data.get('allow', [])
    if len(items) > MAX_ALLOWLIST:
        raise ValueError(f'allowlist has {len(items)} items (max {MAX_ALLOWLIST})')
    for it in items:
        for k in ('pattern', 'modes', 'reason'):
            if not it.get(k):
                raise ValueError(f'allowlist item needs {k}: {it}')
    return items


def normalize(graph):
    """/rosout・/parameter_events・パラメータ用サービスを除く。"""
    return {
        'topics': {k: v for k, v in graph.get('topics', {}).items() if k not in IGNORED_TOPICS},
        'qos': {k: sorted(set(v)) for k, v in graph.get('qos', {}).items() if k not in IGNORED_TOPICS},
        'services': {k: v for k, v in graph.get('services', {}).items() if not PARAM_SERVICE.search(k)},
        'frame_ids': {k: sorted(set(v)) for k, v in graph.get('frame_ids', {}).items() if k not in IGNORED_TOPICS},
    }


def _allowed(name, mode, allow):
    return any(mode in it['modes'] and fnmatch.fnmatch(name, it['pattern']) for it in allow)


def filter_mode(graph, mode, allow):
    g = normalize(graph)
    return {sec: {k: v for k, v in items.items() if not _allowed(k, mode, allow)} for sec, items in g.items()}


def diff(graph_a, mode_a, graph_b, mode_b, allow):
    """差の一覧（空なら一致）。[(section, name, a, b)]"""
    a, b = filter_mode(graph_a, mode_a, allow), filter_mode(graph_b, mode_b, allow)
    out = []
    for sec in ('topics', 'qos', 'services', 'frame_ids'):
        for name in sorted(set(a[sec]) | set(b[sec])):
            if a[sec].get(name) != b[sec].get(name):
                out.append((sec, name, a[sec].get(name), b[sec].get(name)))
    return out


def main(argv=None):
    import argparse
    import json
    import sys
    p = argparse.ArgumentParser(description='compare two public graphs (R-01)')
    p.add_argument('a')
    p.add_argument('mode_a')
    p.add_argument('b')
    p.add_argument('mode_b')
    p.add_argument('--allowlist', required=True)
    args = p.parse_args(argv)
    with open(args.a) as fa, open(args.b) as fb:
        d = diff(json.load(fa), args.mode_a, json.load(fb), args.mode_b, load_allowlist(args.allowlist))
    for row in d:
        print('DIFF', row)
    print('graph diff:', 'EMPTY' if not d else f'{len(d)} item(s)')
    return 0 if not d else 1


if __name__ == '__main__':
    import sys
    sys.exit(main())
