import math

import pytest

from so101_eval import metrics

DT = 0.02  # 50 Hz
LIM = (-1.92, 1.92)


def first_order(start, target, tau, duration=3.0):
    ts, ys = [], []
    t = 0.0
    while t <= duration + 1e-9:
        ts.append(t)
        ys.append(target + (start - target) * math.exp(-t / tau))
        t += DT
    return ts, ys


def second_order(start, target, zeta, wn, duration=3.0):
    ts, ys = [], []
    wd = wn * math.sqrt(1 - zeta ** 2)
    t = 0.0
    while t <= duration + 1e-9:
        e = math.exp(-zeta * wn * t) * (math.cos(wd * t) + zeta / math.sqrt(1 - zeta ** 2) * math.sin(wd * t))
        ts.append(t)
        ys.append(target + (start - target) * e)
        t += DT
    return ts, ys


def constant(value, duration=10.0):
    ts = [i * DT for i in range(int(duration / DT) + 1)]
    return ts, [value] * len(ts)


def run(ts, ys, start, target, duration, profile='step', moving=True, lim=LIM, criteria=None):
    m = metrics.step_metrics(ts, ys, start, target, duration, criteria)
    ok, why, items = metrics.judge(m, lim[0], lim[1], profile, criteria, moving)
    return m, ok, why, items


def test_fast_first_order_passes():
    ts, ys = first_order(0.0, 0.96, tau=0.1)
    m, ok, why, _ = run(ts, ys, 0.0, 0.96, 3.0)
    assert ok, why
    assert m['overshoot_pct'] == 0.0
    assert 0.3 < m['settling_time_s'] < 0.5   # tau*ln(55/1) ≈ 0.40 s


def test_slow_response_fails_settling_and_error():
    ts, ys = first_order(0.0, 0.96, tau=0.8)
    _, ok, why, _ = run(ts, ys, 0.0, 0.96, 3.0)
    assert not ok
    assert any('settling' in w for w in why)


def test_settling_limit_is_two_seconds():
    # 1.0° に入るのが約 2.5 s（tau=0.62）。区間の誤差は 2 s 後も 1° を超える
    ts, ys = first_order(0.0, 0.96, tau=0.62, duration=4.0)
    m, ok, why, _ = run(ts, ys, 0.0, 0.96, 4.0, criteria={'settle_after_s': 3.0})
    assert 2.0 < m['settling_time_s'] < 3.0
    assert not ok and any('settling' in w for w in why)


def test_overshoot_detected():
    ts, ys = second_order(0.0, 0.96, zeta=0.3, wn=10.0)
    m, ok, why, _ = run(ts, ys, 0.0, 0.96, 3.0)
    assert m['overshoot_pct'] > 30
    assert not ok and any('overshoot' in w for w in why)


def test_negative_step_overshoot_direction():
    ts, ys = second_order(0.5, -0.5, zeta=0.5, wn=10.0)
    m = metrics.step_metrics(ts, ys, 0.5, -0.5, 3.0)
    assert 10 < m['overshoot_pct'] < 20  # zeta=0.5 → 16.3 %


def test_small_step_overshoot_not_judged():
    ts, ys = second_order(0.0, math.radians(1.0), zeta=0.3, wn=10.0)
    m, ok, why, items = run(ts, ys, 0.0, math.radians(1.0), 3.0)
    assert not m['overshoot_judged'] and 'overshoot' not in items


def test_not_moving_joint_skips_settling_and_overshoot():
    ts, ys = constant(0.0, 3.0)
    _, ok, why, items = run(ts, ys, 0.0, 0.0, 3.0, moving=False)
    assert ok and not items & {'settling', 'overshoot'}


def test_never_settles_is_inf():
    ts, ys = first_order(0.0, 0.96, tau=5.0)
    m = metrics.step_metrics(ts, ys, 0.0, 0.96, 3.0)
    assert math.isinf(m['settling_time_s'])


# ---- 誤差は最大で、2 s 後〜終わりの全区間（旧: 最後の 0.5 s の平均）----
def test_hold_oscillating_for_nine_seconds_fails():
    ts = [i * DT for i in range(501)]
    ys = [math.radians(1.5) * math.sin(2 * math.pi * 1.0 * t) if t < 9.0 else 0.0 for t in ts]
    m, ok, why, _ = run(ts, ys, 0.0, 0.0, 10.0, profile='hold')
    assert not ok
    assert any('error' in w for w in why) and any('amplitude' in w for w in why)


def test_hold_single_spike_fails_even_if_mean_is_small():
    ts, ys = constant(math.radians(0.75), 10.0)
    ys[300] = math.radians(1.6)
    m, ok, why, _ = run(ts, ys, 0.0, 0.0, 10.0, profile='hold')
    assert m['steady_error_deg'] < 1.0          # 平均は 1° 未満
    assert m['steady_error_max_deg'] > 1.5      # 最大は超えている
    assert not ok and any('error' in w for w in why)


def test_hold_before_settle_window_is_ignored():
    ts, ys = constant(0.0, 10.0)
    for i in range(0, 90):                       # 指令から 1.8 s までは大きくずれていてよい
        ys[i] = math.radians(5.0)
    _, ok, why, _ = run(ts, ys, 0.0, 0.0, 10.0, profile='hold')
    assert ok, why


def test_hold_steady_small_offset_passes():
    ts, ys = constant(math.radians(0.8), 10.0)
    _, ok, why, _ = run(ts, ys, 0.0, 0.0, 10.0, profile='hold')
    assert ok, why


def test_pose_profile_ignores_amplitude_settling_overshoot():
    ts = [i * DT for i in range(151)]
    ys = [math.radians(0.7) * math.sin(2 * math.pi * 5 * t) for t in ts]   # 振幅 0.7° でも pose は誤差だけ
    _, ok, why, items = run(ts, ys, 0.0, 0.0, 3.0, profile='pose')
    assert ok, why
    assert items == {'error', 'limits'}


def test_pose_profile_fails_on_error():
    ts, ys = constant(math.radians(1.2), 3.0)
    _, ok, why, _ = run(ts, ys, 0.0, 0.0, 3.0, profile='pose')
    assert not ok and any('error' in w for w in why)


def test_unknown_profile():
    ts, ys = constant(0.0, 3.0)
    m = metrics.step_metrics(ts, ys, 0.0, 0.0, 3.0)
    with pytest.raises(ValueError):
        metrics.judge(m, -1, 1, 'nope')


def test_limit_violation_margin():
    upper = 1.74533
    ts, ys = constant(upper + math.radians(0.2), 3.0)
    _, ok, why, _ = run(ts, ys, 0.0, upper, 3.0, profile='limits', lim=(-1.74533, upper))
    assert not ok and any('limits' in w for w in why)
    ts, ys = constant(upper + math.radians(0.05), 3.0)
    _, ok, why, _ = run(ts, ys, 0.0, upper, 3.0, profile='limits', lim=(-1.74533, upper))
    assert ok, why


# ---- データが足りないときは FAIL ----
def test_no_samples_invalid():
    m, ok, why, _ = run([], [], 0.0, 1.0, 3.0)
    assert not m['valid'] and not ok


def test_two_samples_only_fails():
    m, ok, why, _ = run([0.0, 3.0], [0.96, 0.96], 0.0, 0.96, 3.0)
    assert not ok and 'insufficient coverage' in why[0]


def test_samples_stop_at_two_seconds_fails():
    ts, ys = first_order(0.0, 0.96, tau=0.1, duration=2.1)
    m, ok, why, _ = run(ts, ys, 0.0, 0.96, 3.0)
    assert not m['valid'] and not ok and 'last sample' in why[0]


def test_late_first_sample_fails():
    ts, ys = first_order(0.0, 0.96, tau=0.1)
    ts, ys = ts[10:], ys[10:]
    m, ok, why, _ = run(ts, ys, 0.0, 0.96, 3.0)
    assert not ok and 'first sample' in why[0]


def test_gap_in_the_middle_fails():
    ts, ys = first_order(0.0, 0.96, tau=0.1)
    keep = [i for i, t in enumerate(ts) if not (1.0 < t < 1.5)]
    m, ok, why, _ = run([ts[i] for i in keep], [ys[i] for i in keep], 0.0, 0.96, 3.0)
    assert not ok and 'gap' in why[0]


def test_sparse_samples_fail_count():
    ts = [i * 0.09 for i in range(34)]   # 約 11 Hz。間隔は 0.1 s 以内だが数が少ない
    ys = [0.96] * len(ts)
    m, ok, why, _ = run(ts, ys, 0.0, 0.96, 3.0)
    assert not ok and 'samples <' in why[0]


def test_step_shorter_than_window_is_invalid():
    ts, ys = constant(0.0, 1.5)
    m, ok, why, _ = run(ts, ys, 0.0, 0.0, 1.5, profile='pose')
    assert not ok and 'window empty' in why[0]


def test_nan_samples_are_dropped_not_counted():
    ts, ys = constant(0.0, 3.0)
    for i in range(0, len(ys), 2):
        ys[i] = float('nan')
    m, ok, why, _ = run(ts, ys, 0.0, 0.0, 3.0, profile='pose')
    assert not ok and 'insufficient coverage' in why[0]


def test_window_problem_requires_margin_after_settle_after_s():
    c = metrics.DEFAULT_CRITERIA
    assert metrics.window_problem(c['settle_after_s']) != ''                     # 区間が空
    assert metrics.window_problem(c['settle_after_s'] + c['min_window_s'] - 0.01) != ''
    assert metrics.window_problem(c['settle_after_s'] + c['min_window_s']) == ''
    assert metrics.window_problem(2.9, {'settle_after_s': 2.5}) != ''            # 基準を変えたときも見る


def test_validate_sequence_windows_names_the_short_steps():
    steps = [{'name': 'a', 'hold_s': 3.0}, {'name': 'b', 'hold_s': 2.0}]
    out = metrics.validate_sequence_windows(steps)
    assert len(out) == 1 and out[0].startswith("step 1 'b'")


def test_parse_overrides_accepts_only_coverage_keys():
    assert metrics.parse_overrides(None) == {} and metrics.parse_overrides({}) == {}
    assert metrics.parse_overrides({'coverage_max_gap_s': '0.2', 'expected_rate_hz': 30}) == {'coverage_max_gap_s': 0.2, 'expected_rate_hz': 30.0}
    for bad in ({'steady_error_deg': 5.0}, {'settle_after_s': 1.0}, {'coverage_max_gap_s': 0}, {'coverage_max_gap_s': -1},
                {'coverage_max_gap_s': float('nan')}, {'coverage_min_fraction': 1.5}, [1, 2]):
        with pytest.raises(ValueError):
            metrics.parse_overrides(bad)


def test_overrides_from_sequence():
    assert metrics.overrides_from_sequence({'steps': [], 'criteria': {'coverage_edge_s': 0.2}}) == {'coverage_edge_s': 0.2}
    assert metrics.overrides_from_sequence({'steps': []}) == {}
    with pytest.raises(ValueError):
        metrics.overrides_from_sequence({'criteria': {'overshoot_pct': 50}})


def test_coverage_override_changes_only_the_coverage_check():
    ts, ys = constant(0.0, 3.0)
    keep = [i for i, t in enumerate(ts) if not (1.0 < t < 1.14)]    # 0.16 s ほどの空き
    ts2, ys2 = [ts[i] for i in keep], [ys[i] for i in keep]
    m, ok, why, _ = run(ts2, ys2, 0.0, 0.0, 3.0, profile='pose')
    assert not ok and 'max gap' in why[0]
    m, ok, why, _ = run(ts2, ys2, 0.0, 0.0, 3.0, profile='pose', criteria={'coverage_max_gap_s': 0.2})
    assert ok
    assert metrics.DEFAULT_CRITERIA['coverage_max_gap_s'] == 0.1


def test_interval_stats():
    assert metrics.interval_stats([]) == (None, None)
    assert metrics.interval_stats([0.02]) == (0.02, 0.02)
    gaps = [0.02] * 99 + [0.5]
    assert metrics.interval_stats(gaps) == (0.5, 0.02)          # 100 個の p99 は 99 番目
    assert metrics.interval_stats(gaps + [0.02]) == (0.5, 0.02)
    assert metrics.interval_stats([0.02] * 98 + [0.5, 0.6]) == (0.6, 0.5)


JOINTS = ['a', 'b', 'c']


def test_initial_state_requires_all_finite_joints():
    assert metrics.initial_state(['b', 'a', 'c'], [2.0, 1.0, 3.0], JOINTS) == {'a': 1.0, 'b': 2.0, 'c': 3.0}
    assert metrics.initial_state(['a', 'b'], [1.0, 2.0], JOINTS) is None                       # 足りない関節
    assert metrics.initial_state(['a', 'b', 'c'], [1.0, float('nan'), 3.0], JOINTS) is None    # NaN
    assert metrics.initial_state(['a', 'b', 'c'], [1.0, 2.0, float('inf')], JOINTS) is None    # inf
    assert metrics.initial_state(['a', 'b', 'c', 'x'], [1.0, 2.0, 3.0, 9.0], JOINTS) == {'a': 1.0, 'b': 2.0, 'c': 3.0}


@pytest.mark.parametrize('start,target', [(float('nan'), 0.0), (0.0, float('nan')), (0.0, float('inf'))])
def test_non_finite_start_or_target_is_invalid_not_pass(start, target):
    ts, ys = constant(0.0)
    m, ok, why, _ = run(ts, ys, start, target, 10.0, profile='pose')
    assert not m['valid'] and not ok and 'non-finite' in why[0]
