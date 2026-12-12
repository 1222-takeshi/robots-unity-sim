"""模倣学習の先生役（決め打ちの監督役）と固定評価タスク集での実測。

先生役の構成（設計メモの役割分担どおり）:

- 到達区間（ブロック上空の経由点まで）: 強化学習・第3ラウンドの
  最良方策（PPO、決定的に動かす）。
- 最終の寄せ・掴む・持ち上げる・運ぶ・置く・離す: 決め打ち手順
  （ヤコビ行列ベースの寄せ＋グリッパ開閉の手順）。
  MoveIt の計画軌道は GPU ワークステーションのこの実行環境では使わない（ROS の
  実行環境とコンテナが要るため）。また、寄せの計算は当初の
  ヤコビ転置では低い位置への寄せで停滞したため、減衰付き
  疑似逆行列（同じくヤコビ行列ベースの決め打ち）に切り替えた。
  この2点は計画との違いとして記録に明記する。

到達・寄せの区間ではグリッパは「開」に保ち、掴んだ後は
「閉」に保つ。開閉の操作は掴む・離すの区間だけで行う
（強化学習の方策のグリッパ出力は使わない）。

失敗の分類は「最初に失敗した段階」で1つに決める:
reach（寄せても掴み位置に届かない）/ grasp（閉じたが掴めない）/
lift（持ち上げの条件を満たせない）/ carry（置き場上空へ運べない）/
place（離した位置が置き場の範囲外）/ color（指定と異なる置き場に
置いた。指定置き場はタスクの zone_color、省略時は color）/
timeout（制限時間 1500 ステップ超過）。

第5ラウンドの拡張（事前登録の対策A）: 最終アプローチ区間
（経由点到達後〜グリッパを閉じるまで）だけに、寄せ終端の状態を
多様化する計画（approach_plan）を差し込めるようにした。計画は
(i) 最終アプローチの多様化（高さの異なる中間点を経由する）と
(ii) ホバー回復（対象物の上方で滞留してから降り切る）の2種で、
到達区間・掴んだ後の手順・成功判定・終端条件（許容 0.015 m
以内で寄せてから閉じる）は変えていない。計画なし（既定）の
振る舞いは従来どおりである。
"""

import numpy as np

from .env import JOINT_NAMES, MAX_STEP_RAD
from .pickplace import (GRIPPER_CLOSED_Q, GRIPPER_OPEN_Q, MAX_STEPS,
                        PLACE_RADIUS_M, PickPlaceEnv, ZONES, task_zone_center)

_GRIPPER_IDX = JOINT_NAMES.index('gripper')
_DLS_DAMPING = 0.05


def dls_action(chain, q, target):
    """減衰付き疑似逆行列による決め打ちの寄せ（ヤコビ行列ベース）。

    アーム5関節について Δq = Jᵀ(JJᵀ + λ²I)⁻¹（目標 − 手先）。
    最大成分が MAX_STEP_RAD を超える場合は全体を比例縮小する。
    gripper の指令は 0。
    """
    q_dict = dict(zip(JOINT_NAMES, q))
    tcp = chain.tcp_position(q_dict)
    jac = chain.jacobian(q_dict)   # 列は chain.joint_names（アーム5関節）
    err = np.asarray(target, dtype=float) - tcp
    gram = jac @ jac.T + (_DLS_DAMPING ** 2) * np.eye(3)
    dq_arm = jac.T @ np.linalg.solve(gram, err)
    peak = np.max(np.abs(dq_arm)) if dq_arm.size else 0.0
    if peak > MAX_STEP_RAD:
        dq_arm = dq_arm * (MAX_STEP_RAD / peak)
    action = np.zeros(len(JOINT_NAMES))
    for i, name in enumerate(chain.joint_names):
        action[JOINT_NAMES.index(name)] = dq_arm[i]
    return action

# 区間ごとのステップ上限（合計 1480 < 制限時間 1500）。
BUDGETS = {'approach_rl': 250, 'approach_jt': 300, 'close': 40,
           'lift': 250, 'carry': 300, 'lower': 300, 'open': 40}
APPROACH_TOL_M = 0.03     # 強化学習の到達区間の終了条件（経由点との距離）
FINAL_TOL_M = 0.015       # 決め打ちの寄せの終了条件

# 第5ラウンドの多様化（最終アプローチ区間の中だけ）で使う値。
VIA_TOL_M = 0.02          # 中間点・ホバー点への寄せの終了条件
VIA_BUDGET = 200          # 中間点・ホバー点への寄せのステップ上限


def draw_approach_plan(rng, kind):
    """多様化の計画を1件引く（決定的: 乱数の消費順序で固定される）。

    kind='varied': 高さの異なる中間点（対象物中心からの高さ）を
    1〜2個引く。2個のときは高い順に並べ、二段の降下にする。
    kind='hover': ホバーの高さ（dz 0.02〜0.05 m）と滞留フレーム数
    （25〜100）を引く。
    """
    if kind == 'varied':
        if int(rng.integers(1, 3)) == 1:
            heights = [float(rng.uniform(0.04, 0.20))]
        else:
            heights = [float(rng.uniform(0.09, 0.20)),
                       float(rng.uniform(0.03, 0.08))]
        return {'kind': 'varied', 'via_heights_m': heights}
    if kind == 'hover':
        return {'kind': 'hover',
                'hover_dz_m': float(rng.uniform(0.02, 0.05)),
                'dwell_frames': int(rng.integers(25, 101))}
    raise ValueError(f'unknown approach plan kind: {kind}')


class Teacher:
    """強化学習の方策＋決め打ち手順の先生役。決定的に動かす。"""

    def __init__(self, rl_model=None):
        self.rl_model = rl_model

    # -- 内部 ------------------------------------------------------------
    def _reach_obs(self, env, target):
        tcp = env.tcp()
        return np.concatenate(
            [env.q, tcp, target, target - tcp]).astype(np.float32)

    def _gripper_hold(self, env, action, goal_q):
        """動きの区間ではグリッパを goal_q に保つ。"""
        action = np.array(action, dtype=float)
        action[_GRIPPER_IDX] = np.clip(
            goal_q - env.q[_GRIPPER_IDX], -MAX_STEP_RAD, MAX_STEP_RAD)
        return action

    def _move_jt(self, env, target, budget, tol_m,
                 gripper_goal=GRIPPER_OPEN_Q):
        """決め打ち（減衰付き疑似逆行列）で target へ寄せる。届けば True。"""
        for _ in range(budget):
            if env.steps >= MAX_STEPS:
                return False
            if np.linalg.norm(env.tcp() - target) <= tol_m:
                return True
            action = dls_action(env.chain, env.q, target)
            env.step(self._gripper_hold(env, action, gripper_goal))
        return np.linalg.norm(env.tcp() - target) <= tol_m

    def _move_rl(self, env, target, budget, tol_m,
                 gripper_goal=GRIPPER_OPEN_Q):
        """強化学習の方策で target へ寄せる。届いたら True。"""
        for _ in range(budget):
            if env.steps >= MAX_STEPS:
                return False
            if np.linalg.norm(env.tcp() - target) <= tol_m:
                return True
            action, _ = self.rl_model.predict(
                self._reach_obs(env, target), deterministic=True)
            env.step(self._gripper_hold(env, action, gripper_goal))
        return np.linalg.norm(env.tcp() - target) <= tol_m

    def _set_gripper(self, env, goal_q, budget):
        """グリッパだけを goal_q まで動かす（腕は止める）。"""
        for _ in range(budget):
            if env.steps >= MAX_STEPS:
                return
            if abs(env.q[_GRIPPER_IDX] - goal_q) < 1e-9:
                return
            action = np.zeros(len(JOINT_NAMES))
            action[_GRIPPER_IDX] = np.clip(
                goal_q - env.q[_GRIPPER_IDX], -MAX_STEP_RAD, MAX_STEP_RAD)
            _, terminated, _, _ = env.step(action)
            if terminated:
                return

    def _hold(self, env, target, frames):
        """target の位置を保ったまま frames ぶん滞留する。"""
        for _ in range(frames):
            if env.steps >= MAX_STEPS:
                return
            action = dls_action(env.chain, env.q, target)
            env.step(self._gripper_hold(env, action, GRIPPER_OPEN_Q))

    def _final_approach(self, env, block, plan):
        """最終アプローチ区間（経由点到達後〜閉じる直前まで）。

        plan が None なら従来どおり掴み位置へ直接寄せる。計画が
        ある場合は、中間点の経由（varied）またはホバーでの滞留
        （hover）を挟んでから、同じ終端条件（FINAL_TOL_M 以内）
        で掴み位置へ寄せる。届かなければ False。
        """
        if plan is not None and plan['kind'] == 'varied':
            for height in plan['via_heights_m']:
                via = block + np.array([0.0, 0.0, height])
                if not self._move_jt(env, via, VIA_BUDGET, VIA_TOL_M):
                    return False
        elif plan is not None and plan['kind'] == 'hover':
            hover = block + np.array([0.0, 0.0, plan['hover_dz_m']])
            if not self._move_jt(env, hover, VIA_BUDGET, FINAL_TOL_M):
                return False
            self._hold(env, hover, plan['dwell_frames'])
        return self._move_jt(env, block, BUDGETS['approach_jt'],
                             FINAL_TOL_M)

    # -- 公開 API ----------------------------------------------------------
    def run(self, env, task, approach_plan=None):
        """1エピソードを実行し、結果の辞書を返す。

        approach_plan は最終アプローチ区間だけの多様化計画
        （draw_approach_plan の戻り値）。None（既定）なら従来の
        振る舞いと同一である。
        """
        env.reset(task)
        block = np.array(task['block_pos'], dtype=float)
        zone = env.target_zone()

        # 1. 到達区間: ブロック上空の経由点まで強化学習の方策で寄せる。
        waypoint = block + np.array([0.0, 0.0, 0.12])
        reached = False
        if self.rl_model is not None:
            reached = self._move_rl(env, waypoint, BUDGETS['approach_rl'],
                                    APPROACH_TOL_M)
        # 2. 最終の寄せ: 決め打ちで掴み位置（ブロック中心）へ。
        if not self._final_approach(env, block, approach_plan):
            return self._result(env, False, 'reach', block, zone,
                                plan=approach_plan)
        # 3. 掴む: グリッパを閉じる。掴めなければ grasp 失敗。
        self._set_gripper(env, GRIPPER_CLOSED_Q, BUDGETS['close'])
        if not env.attached:
            return self._result(env, False, 'grasp', block, zone,
                                plan=approach_plan)
        return self._finish_after_grasp(env, task, block, zone,
                                        plan=approach_plan)

    def takeover(self, env, task):
        """途中の状態から引き継ぎ、寄せ→閉じる→掴んだ後を実行する。

        env.reset は呼ばない（環境状態は呼び出し側が用意する）。
        手順は第8ラウンド段階Aの診断bの引き継ぎ手順そのもので、
        到達区間（強化学習の方策）は使わない。戻り値は run() と
        同じキーに、'reached_tol'（寄せが許容に届いたか）と
        'approach_steps'（寄せに使った環境ステップ数）を足した
        辞書。
        """
        block = np.array(task['block_pos'], dtype=float)
        zone = task_zone_center(task)
        # 1. 寄せ: 対象物中心へ（グリッパは開を目標にする）。
        start_steps = env.steps
        reached = self._move_jt(env, block, BUDGETS['approach_jt'],
                                FINAL_TOL_M)
        approach_steps = env.steps - start_steps
        # 2. 閉じる。
        self._set_gripper(env, GRIPPER_CLOSED_Q, BUDGETS['close'])
        if not env.attached:
            stage = 'grasp' if reached else 'reach'
            result = self._result(env, False, stage, block, zone)
        else:
            result = self._finish_after_grasp(env, task, block, zone)
        result['reached_tol'] = bool(reached)
        result['approach_steps'] = int(approach_steps)
        return result

    def _finish_after_grasp(self, env, task, block, zone, plan=None):
        """掴んだ後の手順（段階4〜7）。初期化はしない。"""
        # 4. 持ち上げ: 真上へ運び、高さの条件（5 cm 以上を1秒）を満たす。
        lift_point = block + np.array([0.0, 0.0, 0.12])
        for _ in range(BUDGETS['lift']):
            if env.lift_achieved or env.steps >= MAX_STEPS:
                break
            action = dls_action(env.chain, env.q, lift_point)
            env.step(self._gripper_hold(env, action, GRIPPER_CLOSED_Q))
        if not env.lift_achieved:
            return self._result(env, False, 'lift', block, zone,
                                plan=plan)
        # 5. 運搬: 置き場の上空へ。
        carry_point = zone + np.array([0.0, 0.0, 0.12])
        if not self._move_jt(env, carry_point, BUDGETS['carry'],
                             APPROACH_TOL_M, gripper_goal=GRIPPER_CLOSED_Q):
            return self._result(env, False, 'carry', block, zone,
                                plan=plan)
        # 6. 置く: 置き場の中心へ下ろす（掴みのずれを差し引いて合わせる）。
        place_tcp = zone - env.grasp_offset
        if not self._move_jt(env, place_tcp, BUDGETS['lower'], FINAL_TOL_M,
                             gripper_goal=GRIPPER_CLOSED_Q):
            return self._result(env, False, 'place', block, zone,
                                plan=plan)
        # 7. 離す: グリッパを開き、置かれた位置と指定置き場で判定する。
        self._set_gripper(env, GRIPPER_OPEN_Q, BUDGETS['open'])
        if env.steps >= MAX_STEPS and not env.released:
            return self._result(env, False, 'timeout', block, zone,
                                plan=plan)
        placed = env.object_pos
        dist = float(np.hypot(placed[0] - zone[0], placed[1] - zone[1]))
        if dist <= PLACE_RADIUS_M:
            return self._result(env, True, None, block, zone, dist,
                                plan=plan)
        for color, center in ZONES.items():
            if color == task.get('zone_color', task['color']):
                continue
            if np.hypot(placed[0] - center[0],
                        placed[1] - center[1]) <= PLACE_RADIUS_M:
                return self._result(env, False, 'color', block, zone,
                                    dist, plan=plan)
        return self._result(env, False, 'place', block, zone, dist,
                            plan=plan)

    def _result(self, env, success, stage, block, zone, placed_dist=None,
                plan=None):
        if not success and stage is None:
            stage = 'timeout'
        if (not success and stage != 'timeout'
                and env.steps >= MAX_STEPS):
            stage = 'timeout'
        return {'success': bool(success),
                'failure_stage': None if success else stage,
                'steps': env.steps,
                'lift_achieved': bool(env.lift_achieved),
                'object_pos': [float(v) for v in env.object_pos],
                'placed_distance_m': placed_dist,
                'approach_plan': plan}


def evaluate_teacher(tasks, rl_model=None, urdf_path=None):
    """固定タスク集で先生役を測る。戻り値: (結果列, 集計の辞書)。"""
    env = PickPlaceEnv(urdf_path)
    teacher = Teacher(rl_model)
    results = []
    for i, task in enumerate(tasks):
        r = teacher.run(env, task)
        r['index'] = i
        r['color'] = task['color']
        r['zone_color'] = task.get('zone_color', task['color'])
        r['block_pos'] = [float(v) for v in task['block_pos']]
        results.append(r)
    successes = sum(1 for r in results if r['success'])
    breakdown = {}
    for r in results:
        if not r['success']:
            breakdown[r['failure_stage']] = \
                breakdown.get(r['failure_stage'], 0) + 1
    summary = {'successes': successes, 'episodes': len(results),
               'success_rate': successes / len(results) if results else 0.0,
               'failure_breakdown': breakdown,
               'mean_steps': float(np.mean([r['steps'] for r in results]))}
    return results, summary
