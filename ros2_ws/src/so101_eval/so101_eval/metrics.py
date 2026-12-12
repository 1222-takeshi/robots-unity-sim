"""ステップ応答の指標と合否判定（ROS に依存しない部分）。

入力は 1 つの指令区間（ステップ）の 1 関節ぶん:
  times    : 指令を出した時刻からの経過時間 [s]（昇順）
  actual   : /joint_states の position [rad]
  start    : ステップ直前の目標 [rad]
  target   : このステップの目標 [rad]（受ける側で可動範囲に制限された後の値）
  duration : ステップの長さ [s]

判定の対象（profile）:
  hold   : 静止保持。誤差の最大 ≤ 1.0°、振幅 ≤ 0.5°、可動範囲
  step   : 単関節のステップ。誤差の最大 ≤ 1.0°、整定 ≤ 2.0 s、行き過ぎ ≤ 10%（動く関節だけ）、可動範囲
  pose   : 6 関節同時の姿勢。誤差の最大 ≤ 1.0°、可動範囲
  limits : 範囲外の指令。誤差の最大 ≤ 1.0°（制限された目標に対して）、可動範囲
誤差と振幅は、指令から settle_after_s（2.0 s）後〜ステップの終わりの全区間で見る（平均ではなく最大）。
可動範囲は、記録の最小・最大が URDF の範囲 ±0.1° に入っていること。

データが足りないとき（最初・最後のサンプルが区間の端から離れている、途切れている、数が少ない）は、
判定できなかったものとして FAIL にする（valid=False）。足りないデータの中に誤差の違反がすでに見えていれば、
その理由も残す（analyze は、ノードが止まっていても INVALID にせず FAIL にする）。
"""
import math

DEFAULT_CRITERIA = {
    'steady_error_deg': 1.0,     # 誤差（最大）の上限
    'settling_time_s': 2.0,      # 整定時間の上限（誤差が steady_error_deg 以内に入って出なくなるまで）
    'overshoot_pct': 10.0,       # 行き過ぎの上限（ステップの大きさに対する %）
    'limit_margin_deg': 0.1,     # 可動範囲を超えてよい量
    'settle_after_s': 2.0,       # 誤差と振幅を見る区間の始まり（指令からの経過）
    'min_window_s': 0.5,         # 誤差と振幅を見る区間（ステップの長さ − settle_after_s）の最低限の長さ
    'amplitude_deg': 0.5,        # 区間内の振幅（最大−最小の半分）の上限（hold のみ）
    'min_step_for_overshoot_deg': 2.0,  # これより小さいステップでは行き過ぎを判定しない（% が意味を持たないため）
    # データの十分さ
    'coverage_edge_s': 0.1,      # 最初のサンプルは t ≤ これ、最後のサンプルは t ≥ duration − これ
    'coverage_max_gap_s': 0.1,   # サンプルの間隔の最大
    'expected_rate_hz': 50.0,    # 期待する受信周期
    'coverage_min_fraction': 0.8,  # サンプル数が expected_rate_hz × duration のこの割合以上
    # ノード自身が止まったか（カバー率が足りないとき、アームの FAIL ではなく INVALID にするための基準）
    'stall_margin_s': 0.1,       # ノードのタイマーの間隔が、周期（rate_hz の逆数）+ これを超えたら、そのステップは「ノードが止まった」
}

# 外から変えてよい基準（シーケンスの YAML の criteria:、評価ノードのパラメータ、analyze の key=value）。
# 合否のしきい値（誤差・整定・行き過ぎ・振幅・可動範囲）は、ここからは変えられない。
OVERRIDABLE_CRITERIA = ('coverage_edge_s', 'coverage_max_gap_s', 'expected_rate_hz', 'coverage_min_fraction', 'stall_margin_s')

PROFILE_ITEMS = {
    'hold': ('error', 'amplitude', 'limits'),
    'step': ('error', 'settling', 'overshoot', 'limits'),
    'pose': ('error', 'limits'),
    'limits': ('error', 'limits'),
}


def parse_overrides(data):
    """{基準名: 値} を検証して dict にする。変えてよい基準（OVERRIDABLE_CRITERIA）以外、正でない値、
    coverage_min_fraction が 1 を超える値は ValueError。None や空は {}。"""
    if not data:
        return {}
    if not isinstance(data, dict):
        raise ValueError('criteria must be a mapping')
    out = {}
    for k, v in data.items():
        if k not in OVERRIDABLE_CRITERIA:
            raise ValueError(f"criteria '{k}' cannot be overridden (allowed: {', '.join(OVERRIDABLE_CRITERIA)})")
        v = float(v)
        if not (math.isfinite(v) and v > 0):
            raise ValueError(f"criteria '{k}' must be > 0, got {v}")
        if k == 'coverage_min_fraction' and v > 1.0:
            raise ValueError("criteria 'coverage_min_fraction' must be <= 1")
        out[k] = v
    return out


def overrides_from_sequence(data):
    """シーケンスの YAML（dict）の criteria: を検証して返す。無ければ {}。"""
    return parse_overrides(data.get('criteria')) if isinstance(data, dict) else {}


def interval_stats(gaps):
    """受信の間隔のリストから (最大, p99) を返す（p99 は最近傍順位法）。空なら (None, None)。"""
    if not gaps:
        return None, None
    g = sorted(gaps)
    idx = min(len(g) - 1, max(0, math.ceil(0.99 * len(g)) - 1))
    return g[-1], g[idx]


def _deg(rad):
    return math.degrees(rad)


def _criteria(criteria):
    c = dict(DEFAULT_CRITERIA)
    c.update(criteria or {})
    return c


def window_problem(hold_s, criteria=None):
    """ステップの長さ hold_s で、誤差を見る区間が十分に残るか。足りなければ理由、よければ空文字。

    区間は settle_after_s 後〜ステップの終わり。min_window_s 未満なら判定がほとんど（または全く）できない。
    """
    c = _criteria(criteria)
    window = hold_s - c['settle_after_s']
    if window < c['min_window_s']:
        return (f"hold_s {hold_s:.2f} s leaves a {max(window, 0.0):.2f} s window after settle_after_s "
                f"{c['settle_after_s']:.2f} s (need >= {c['min_window_s']:.2f} s)")
    return ''


def validate_sequence_windows(steps, criteria=None):
    """load_sequence の結果のうち、判定区間が足りないステップを 'step N name: 理由' のリストで返す。"""
    out = []
    for i, s in enumerate(steps):
        why = window_problem(s['hold_s'], criteria)
        if why:
            out.append(f"step {i} '{s['name']}': {why}")
    return out


def initial_state(names, positions, joint_names):
    """最初の /joint_states から、全関節が揃っていて有限な {名前: position} を返す。揃わない・NaN/inf を含むなら None。"""
    cur = {n: p for n, p in zip(names, positions) if n in joint_names}
    if len(cur) != len(joint_names) or not all(math.isfinite(p) for p in cur.values()):
        return None
    return cur


def check_coverage(times, duration, criteria=None):
    """(十分か, 理由) を返す。times は昇順の経過時間。"""
    c = _criteria(criteria)
    n = len(times)
    if n < 2:
        return False, f'insufficient coverage: {n} samples'
    if times[0] > c['coverage_edge_s']:
        return False, f"insufficient coverage: first sample at {times[0]:.3f} s"
    if times[-1] < duration - c['coverage_edge_s']:
        return False, f"insufficient coverage: last sample at {times[-1]:.3f} s of {duration:.3f} s"
    gap = max(b - a for a, b in zip(times, times[1:]))
    if gap > c['coverage_max_gap_s']:
        return False, f"insufficient coverage: max gap {gap:.3f} s"
    need = c['coverage_min_fraction'] * c['expected_rate_hz'] * duration
    if n < need:
        return False, f"insufficient coverage: {n} samples < {need:.0f}"
    return True, ''


def step_metrics(times, actual, start, target, duration, criteria=None):
    """1 関節・1 ステップの指標を dict で返す。データが足りなければ valid=False。"""
    c = _criteria(criteria)
    if not (math.isfinite(start) and math.isfinite(target)):
        return {'valid': False, 'reason': f'non-finite start/target: start={start}, target={target}', 'samples': 0}
    pairs = sorted((t, a) for t, a in zip(times, actual)
                   if t >= 0.0 and a is not None and math.isfinite(a))
    ok, reason = check_coverage([t for t, _ in pairs], duration, c)
    if not ok:
        out = {'valid': False, 'reason': reason, 'samples': len(pairs)}
        # 足りないデータでも、すでに観測できた誤差の違反は隠さない（判定側が FAIL にする）
        seen = [abs(a - target) for t, a in pairs if t >= c['settle_after_s']]
        if seen:
            out['observed_error_max_deg'] = _deg(max(seen))
        return out
    tol = math.radians(c['steady_error_deg'])

    # 誤差と振幅: settle_after_s 後〜終わりの全区間（最大で判定する。平均は参考値）
    win_pos = [a for t, a in pairs if t >= c['settle_after_s']]
    if not win_pos:
        return {'valid': False, 'reason': f"window empty: step ({duration:.2f} s) is shorter than settle_after_s", 'samples': len(pairs)}
    errs = [abs(a - target) for a in win_pos]
    amplitude = (max(win_pos) - min(win_pos)) / 2.0

    # 整定時間: 最後に |誤差| > tol だったサンプルの次の時刻（最初から入っていれば 0。最後まで出ていれば inf）
    settling = 0.0
    for i, (t, a) in enumerate(pairs):
        if abs(a - target) > tol:
            settling = pairs[i + 1][0] if i + 1 < len(pairs) else math.inf

    step = target - start
    direction = 1.0 if step >= 0 else -1.0
    beyond = max(0.0, max((a - target) * direction for _, a in pairs))
    overshoot_pct = (beyond / abs(step) * 100.0) if abs(step) > 1e-9 else 0.0

    return {
        'valid': True,
        'samples': len(pairs),
        'duration_s': duration,
        'step_deg': _deg(step),
        'steady_error_deg': _deg(sum(errs) / len(errs)),        # 参考（平均）
        'steady_error_max_deg': _deg(max(errs)),
        'amplitude_deg': _deg(amplitude),
        'settling_time_s': settling,
        'overshoot_pct': overshoot_pct,
        'overshoot_judged': _deg(abs(step)) >= c['min_step_for_overshoot_deg'],
        'min_deg': _deg(min(a for _, a in pairs)),
        'max_deg': _deg(max(a for _, a in pairs)),
    }


def judge(m, lower, upper, profile='step', criteria=None, moving=True):
    """step_metrics の結果に合否を付ける。lower/upper は可動範囲 [rad]。

    戻り値: (合格か, 理由のリスト, 判定した項目の集合)。
    moving が False（このステップで動かさない関節）のときは、整定と行き過ぎを見ない。
    """
    c = _criteria(criteria)
    if profile not in PROFILE_ITEMS:
        raise ValueError(f'unknown profile: {profile}')
    if not m.get('valid'):
        reasons = [m.get('reason', 'invalid')]
        if m.get('observed_error_max_deg', 0.0) > c['steady_error_deg']:
            reasons.append(f"observed error {m['observed_error_max_deg']:.3f} deg > {c['steady_error_deg']} (data incomplete)")
        return False, reasons, set()
    items = set(PROFILE_ITEMS[profile])
    if not moving:
        items -= {'settling', 'overshoot'}
    fails = []
    if 'error' in items and m['steady_error_max_deg'] > c['steady_error_deg']:
        fails.append(f"error {m['steady_error_max_deg']:.3f} deg > {c['steady_error_deg']}")
    if 'amplitude' in items and m['amplitude_deg'] > c['amplitude_deg']:
        fails.append(f"amplitude {m['amplitude_deg']:.3f} deg > {c['amplitude_deg']}")
    if 'settling' in items and m['settling_time_s'] > c['settling_time_s']:
        fails.append(f"settling {m['settling_time_s']:.3f} s > {c['settling_time_s']}")
    if 'overshoot' in items:
        if not m['overshoot_judged']:
            items.discard('overshoot')
        elif m['overshoot_pct'] > c['overshoot_pct']:
            fails.append(f"overshoot {m['overshoot_pct']:.1f} % > {c['overshoot_pct']}")
    if 'limits' in items:
        lo, hi = _deg(lower) - c['limit_margin_deg'], _deg(upper) + c['limit_margin_deg']
        if m['min_deg'] < lo or m['max_deg'] > hi:
            fails.append(f"outside limits: [{m['min_deg']:.3f}, {m['max_deg']:.3f}] deg vs [{lo:.3f}, {hi:.3f}]")
    return not fails, fails, items
