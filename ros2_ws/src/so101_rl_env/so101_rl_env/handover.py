"""引き継ぎ梯子の到達時点・区間増分を集計し、登録済みの判定帯を適用する。"""

T1_DIST_M = 0.06
T2_DIST_M = 0.03  # pickplace.GRASP_TOL_M と同値
POINTS = ('T0', 'T1', 'T2', 'T3')
SEGMENTS = ('D0', 'D1', 'D2', 'D3')
SEGMENT_START_POINT = {'D0': 'T0', 'D1': 'T1', 'D2': 'T2', 'D3': 'T3'}


def handover_points(dists, attached):
    """各ステップ実行後の距離・付着から、T1〜T3の初到達を1始まりで返す。"""
    return {
        'T1': next((step for step, dist in enumerate(dists, 1)
                    if dist <= T1_DIST_M), None),
        'T2': next((step for step, dist in enumerate(dists, 1)
                    if dist <= T2_DIST_M), None),
        'T3': next((step for step, flag in enumerate(attached, 1)
                    if flag), None),
    }


def ladder_seed_summary(rows):
    """1種ぶんのタスク行から、時点別の到達・完遂と区間増分を集計する。"""
    policy_successes = sum(1 for row in rows if row['policy_success'])
    points = {}
    for point in POINTS:
        n = c = recovery = regression = 0
        for row in rows:
            if point == 'T0':
                success = row['t0_success']
            else:
                handover = row['handover'][point]
                if handover is None:
                    continue
                success = handover['success']
            n += 1
            if success:
                c += 1
                recovery += int(not row['policy_success'])
            elif row['policy_success']:
                regression += 1
        points[point] = {
            'n': n, 'c': c, 'rate': c / n if n else None,
            'recovery': recovery, 'regression': regression,
            'r': c - policy_successes,
        }

    r0, r1, r2, r3 = (points[point]['r'] for point in POINTS)
    return {
        'episodes': len(rows),
        'policy_successes': policy_successes,
        'points': points,
        'segments': {'D0': r0 - r1, 'D1': r1 - r2, 'D2': r2 - r3, 'D3': r3},
    }


def judge_ladder(seed_summaries):
    """3種の等重み平均と合算完遂率から主座とT3の再現を判定する。"""
    seed_count = len(seed_summaries)
    segment_totals = {
        segment: sum(seed['segments'][segment] for seed in seed_summaries)
        for segment in SEGMENTS
    }
    mean_segments = {
        segment: total / seed_count for segment, total in segment_totals.items()
    }
    pooled_rates = {}
    for point in POINTS:
        n = sum(seed['points'][point]['n'] for seed in seed_summaries)
        c = sum(seed['points'][point]['c'] for seed in seed_summaries)
        pooled_rates[point] = c / n if n else None

    # 同点では区間順を保ち、差は件数の合計から計算する。
    max_segment, second_segment = sorted(
        SEGMENTS, key=segment_totals.__getitem__, reverse=True)[:2]
    gap = (segment_totals[max_segment] - segment_totals[second_segment]) / seed_count
    start_rate = pooled_rates[SEGMENT_START_POINT[max_segment]]
    hold_reason = None
    if start_rate is None or start_rate < 0.90:
        hold_reason = 'state_health'
    elif gap < 10:
        hold_reason = 'gap_too_small'
    main_segment = max_segment if hold_reason is None else None

    seed_max_segments = [
        max(SEGMENTS, key=seed['segments'].__getitem__) for seed in seed_summaries
    ]
    t3_rate = pooled_rates['T3']
    t3_reproduction = 'hold'
    if t3_rate is not None:
        if t3_rate >= 0.90:
            t3_reproduction = 'reproduced'
        elif t3_rate < 0.80:
            t3_reproduction = 'not_reproduced'

    return {
        'mean_segments': mean_segments,
        'pooled_rates': pooled_rates,
        'max_segment': max_segment,
        'second_segment': second_segment,
        'gap': gap,
        'main_segment': main_segment,
        'hold_reason': hold_reason,
        'seed_max_segments': seed_max_segments,
        'single_seed_dependence': (
            main_segment is not None and seed_max_segments.count(main_segment) == 1),
        't3_reproduction': t3_reproduction,
    }
