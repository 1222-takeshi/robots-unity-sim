"""立て直しの控えから教師を実行する入口（VLA-6 T2）。

環境の時計だけを 0 にし、再センタリング・スナップ・再把持はしない。
画像キャッシュは T1b、部分実演の採否と記録配線は T3/T4 の範囲。
"""

import numpy as np

from .collect_corrections import Float32RecordingEnv
from .env import JOINT_NAMES
from .pickplace import (GRASP_TOL_M, GRIPPER_OPEN_THRESH, LIFT_HEIGHT_M,
                        LIFT_HOLD_STEPS, MAX_STEPS, PLACE_RADIUS_M, PickPlaceEnv)
from .recovery_snapshot import restore_snapshot
from .teacher import Teacher


class _EventCountingEnv(Float32RecordingEnv):
    def __init__(self, env):
        super().__init__(env)
        self.grasp_events = self.release_events = 0

    def step(self, action):
        obs, terminated, truncated, info = super().step(action)
        self.grasp_events += int(info['grasp_event'])
        self.release_events += int(info['release_event'])
        return obs, terminated, truncated, info


def _require(condition, message):
    if not condition:
        raise ValueError(message)


def _check_entry_state(env, task, entry):
    # 落下後の区間帰属は未確定なので、黙って扱わない。
    _require(not env.released, '解放済みの状態は受け付けません')
    block = np.array(task['block_pos'], dtype=float)
    resolved = task.get('_resolved_object')
    _require(resolved is None or np.array_equal(resolved['start_center_m'], block),
             'start_center_m が block_pos と一致しません')
    _require(env.lift_streak < LIFT_HOLD_STEPS or env.lift_achieved,
             'lift_streak が成立数以上なのに lift_achieved でありません')
    _require(env.lift_streak == 0 or env.object_pos[2] - env.start_rest_z >= LIFT_HEIGHT_M,
             'lift_streak があるのに物体が持ち上がっていません')
    if entry == 'postgrasp':
        _require(env.attached, 'postgrasp は付着中の状態が必要です')
        _require(env.q[JOINT_NAMES.index('gripper')] > GRIPPER_OPEN_THRESH,
                 'gripper が開なのに付着しています')
        # ずれていると最初の step で物体がワープする。
        _require(np.array_equal(env.object_pos, env.tcp() + env.grasp_offset),
                 'object_pos が tcp + grasp_offset と一致しません')
        _require(np.linalg.norm(env.grasp_offset) <= GRASP_TOL_M,
                 'grasp_offset が掴みの成立距離を超えています')
    else:
        _require(not env.attached, 'unattached は未付着の状態が必要です')
        _require(np.array_equal(env.object_pos, block), 'object_pos が block_pos と違います')
        _require(not np.any(env.grasp_offset), '未付着なのに grasp_offset があります')
        _require(not env.lift_achieved, '未付着なのに lift_achieved です')


def run_teacher_entry(task, snapshot, *, entry, task_id, object_provenance,
                      urdf_path=None):
    """控えから教師を実行し、(記録用 env, 結果の辞書) を返す。

    unattached は寄せから、postgrasp は掴みずれを保って付着後から再開する。
    不正な控えや入口は ValueError、教師成功と終端の不一致は terminal_mismatch。
    placed_distance_m は指定置き場との水平距離で、未解放なら None。
    """
    _require(entry in ('unattached', 'postgrasp'), f'未知の entry です: {entry!r}')
    base = restore_snapshot(PickPlaceEnv(urdf_path), task, snapshot,
                            task_id=task_id, object_provenance=object_provenance)
    _check_entry_state(base, task, entry)
    env = _EventCountingEnv(base)
    # reset を呼ぶと復元した状態が消えるので、観測キャッシュだけを合わせる。
    env._obs = base._obs()
    teacher = Teacher()
    if entry == 'postgrasp':
        block = np.asarray(task['block_pos'], dtype=float)
        result = teacher._finish_after_grasp(env, task, block, env.target_zone())
    else:
        result = teacher.takeover(env, task)

    distance = None
    if env.released:
        dx, dy = env.object_pos[:2] - env.target_zone()[:2]
        distance = float(np.hypot(dx, dy))
    # grasp_events は閉閾値を跨いで掴み判定した件数。unattached の成功には必須。
    grasp_ok = env.grasp_events == 0 if entry == 'postgrasp' else env.grasp_events >= 1
    verified = (env.released and env.lift_achieved and not env.attached
                and distance <= PLACE_RADIUS_M and env.steps <= MAX_STEPS
                and env.release_events == 1 and grasp_ok)
    success = bool(result['success'] and verified)
    if result['success']:
        end_reason = 'success' if success else 'terminal_mismatch'
    else:
        end_reason = result['failure_stage']
    result.update(
        success=success, failure_stage=None if success else end_reason,
        end_reason=end_reason, entry=entry, source_step=snapshot['source_step'],
        steps=env.steps, released=bool(env.released),
        lift_achieved=bool(env.lift_achieved), placed_distance_m=distance,
        grasp_events=env.grasp_events, release_events=env.release_events)
    return env, result
