"""SO-101 色分けピック＆プレース課題の軽量環境（模倣学習の評価用）。

正式な事前登録を行う前提の「案」の実装。
運動学のみのシミュレーションで、掴みは次のように単純化する
（この前提は評価の記録にも明記する）:

- グリッパを閉じる指令が「閉」状態に達した瞬間に、手先（TCP）が
  対象物の中心から GRASP_TOL_M 以内にあれば掴めたものとする。
- 掴んでいる間、対象物は手先に固定されてついてくる
  （掴んだ瞬間のずれ＝オフセットを保持する）。
- グリッパを開くと対象物はその場の (x, y) のまま机の高さ
  （BLOCK_REST_Z）に落ちて静止する。物理（落下・滑り・衝突）は
  扱わない。

関節の動き（行動の丸め方）は到達課題の環境（env.py）と同じ:
1ステップの増分を ±MAX_STEP_RAD に切り詰め、関節範囲に切り詰める。
"""

import numpy as np

from .env import JOINT_NAMES, MAX_STEP_RAD
from .kinematics import load_chain
from .policies import jacobian_transpose_action
from .targets import sample_config
from .urdf import default_urdf_path

DT = 0.02                    # 制御周期 [s]（50 Hz、ドライバと同じ）
MAX_STEPS = 1500             # 制限時間 30 秒
BLOCK_REST_Z = 0.02          # 机に置かれたブロック中心の高さ [m]
LIFT_HEIGHT_M = 0.05         # 「持ち上げた」とみなす高さ [m]
LIFT_HOLD_STEPS = 50         # その高さを保つ時間（1 秒 = 50 ステップ）
PLACE_RADIUS_M = 0.05        # 置き場の中心からの許容半径 [m]
GRASP_TOL_M = 0.03           # 掴みが成立する手先と対象物の距離 [m]
GRIPPER_OPEN_Q = 0.0         # グリッパ開の関節値 [rad]
GRIPPER_CLOSED_Q = 1.0       # グリッパ閉の関節値 [rad]
GRIPPER_CLOSED_THRESH = 0.8  # これ以上で「閉」状態とみなす
GRIPPER_OPEN_THRESH = 0.2    # これ以下で「開」状態とみなす

COLORS = ('red', 'green', 'blue', 'yellow')
# 置き場は色ごとに固定（机の手前側、半径 0.26 m、方位角 ±16° / ±48°）。
_ZONE_RADIUS_M = 0.26
_ZONE_AZIMUTH_DEG = {'red': -48.0, 'green': -16.0,
                     'blue': 16.0, 'yellow': 48.0}


def zone_center(color, rest_z=BLOCK_REST_Z):
    """色に対応する置き場の中心 (3,) [m]。"""
    az = np.radians(_ZONE_AZIMUTH_DEG[color])
    return np.array([_ZONE_RADIUS_M * np.cos(az),
                     _ZONE_RADIUS_M * np.sin(az), float(rest_z)])


ZONES = {c: zone_center(c) for c in COLORS}


def task_zone_center(task):
    """タスクに対応する置き場の中心 (3,) [m] を返す（np.array のコピー）。"""
    zone_color = task.get('zone_color', task['color'])
    resolved = task.get('_resolved_object')
    if resolved is not None:
        if resolved.get('zone_center_m') is not None:
            return np.array(resolved['zone_center_m'], dtype=float, copy=True)
        return zone_center(
            zone_color, float(resolved['release_rest_center_height_m']))
    return ZONES[zone_color].copy()

# 観測: 関節6 + 手先3 + 対象物位置3 + 色 one-hot 4 + 置き場中心3 + 掴み有無1
OBS_DIM = 20


class PickPlaceEnv:
    """色分けピック＆プレース課題（運動学のみ、理想追従）。"""

    def __init__(self, urdf_path=None):
        self.chain = load_chain(urdf_path or default_urdf_path())
        self.lower = np.array([self.chain.limits[n][0] for n in JOINT_NAMES])
        self.upper = np.array([self.chain.limits[n][1] for n in JOINT_NAMES])
        self.q = np.zeros(len(JOINT_NAMES))
        self.object_pos = np.zeros(3)
        self.color = COLORS[0]
        self.zone_color = self.color
        self.start_rest_z = float(BLOCK_REST_Z)
        self.release_rest_z = float(BLOCK_REST_Z)
        self._target_zone = ZONES[self.zone_color].copy()
        self.attached = False
        self.grasp_offset = np.zeros(3)
        self.steps = 0
        self.lift_streak = 0
        self.lift_achieved = False
        self.released = False

    # -- 内部 ------------------------------------------------------------
    def _q_dict(self):
        return dict(zip(JOINT_NAMES, self.q))

    def tcp(self):
        return self.chain.tcp_position(self._q_dict())

    def target_zone(self):
        return self._target_zone.copy()

    def _obs(self):
        onehot = np.zeros(len(COLORS))
        onehot[COLORS.index(self.color)] = 1.0
        return np.concatenate([
            self.q, self.tcp(), self.object_pos, onehot,
            self.target_zone(), [1.0 if self.attached else 0.0]])

    # -- 公開 API ----------------------------------------------------------
    def reset(self, task):
        """task: {'block_pos': (3,), 'color': 色名}。開始姿勢はホーム固定。

        任意の 'zone_color' は指定置き場の色（省略時は color と同じ）。
        '_resolved_object' がある場合は解決済みの開始中心・開始/解放高さ・
        置き場中心を使用する。
        """
        self.q = np.zeros(len(JOINT_NAMES))
        self.color = task['color']
        self.zone_color = task.get('zone_color', task['color'])
        resolved = task.get('_resolved_object')
        if resolved is not None:
            self.object_pos = np.array(resolved['start_center_m'], dtype=float)
            self.start_rest_z = float(resolved['start_rest_center_height_m'])
            self.release_rest_z = float(
                resolved['release_rest_center_height_m'])
            if resolved.get('zone_center_m') is not None:
                self._target_zone = np.array(
                    resolved['zone_center_m'], dtype=float)
            else:
                self._target_zone = zone_center(
                    self.zone_color, self.release_rest_z)
        else:
            self.object_pos = np.array(task['block_pos'], dtype=float)
            self.start_rest_z = float(BLOCK_REST_Z)
            self.release_rest_z = float(BLOCK_REST_Z)
            self._target_zone = zone_center(self.zone_color)
        self.attached = False
        self.grasp_offset = np.zeros(3)
        self.steps = 0
        self.lift_streak = 0
        self.lift_achieved = False
        self.released = False
        return self._obs()

    def step(self, action):
        """action: 6 関節ぶんの「1ステップで動かす量」[rad]。

        戻り値: (観測, terminated, truncated, info)。
        info には tcp / object_pos / attached / lift_achieved /
        grasp_event（このステップで掴み判定が起きたか）/
        release_event（このステップで離したか）/ steps を入れる。
        """
        action = np.asarray(action, dtype=float)
        prev_gripper = self.q[JOINT_NAMES.index('gripper')]
        clipped = np.clip(action, -MAX_STEP_RAD, MAX_STEP_RAD)
        self.q = np.clip(self.q + clipped, self.lower, self.upper)
        self.steps += 1
        gripper = self.q[JOINT_NAMES.index('gripper')]

        grasp_event = False
        release_event = False
        tcp = self.tcp()
        if (not self.attached
                and prev_gripper < GRIPPER_CLOSED_THRESH
                and gripper >= GRIPPER_CLOSED_THRESH):
            grasp_event = True
            if np.linalg.norm(tcp - self.object_pos) <= GRASP_TOL_M:
                self.attached = True
                self.grasp_offset = self.object_pos - tcp
        elif (self.attached
                and prev_gripper > GRIPPER_OPEN_THRESH
                and gripper <= GRIPPER_OPEN_THRESH):
            release_event = True
            self.attached = False
            self.released = True
            self.object_pos = np.array(
                [self.object_pos[0], self.object_pos[1], self.release_rest_z])

        if self.attached:
            self.object_pos = self.tcp() + self.grasp_offset

        if self.object_pos[2] - self.start_rest_z >= LIFT_HEIGHT_M:
            self.lift_streak += 1
            if self.lift_streak >= LIFT_HOLD_STEPS:
                self.lift_achieved = True
        else:
            self.lift_streak = 0

        terminated = release_event
        truncated = (not terminated) and self.steps >= MAX_STEPS
        info = {'tcp': self.tcp(), 'object_pos': self.object_pos.copy(),
                'attached': self.attached,
                'lift_achieved': self.lift_achieved,
                'grasp_event': grasp_event,
                'release_event': release_event,
                'steps': self.steps}
        return self._obs(), terminated, truncated, info


def jt_reachable(chain, target, max_steps=250, tol_m=0.02):
    """ホームからヤコビ転置の決め打ちで target に届くか（生成時の検査）。

    到達課題の固定評価と同じ物差し（250 ステップ、許容 0.02 m）。
    """
    q = np.zeros(len(JOINT_NAMES))
    target = np.asarray(target, dtype=float)
    for _ in range(max_steps):
        action = jacobian_transpose_action(chain, q, target)
        clipped = np.clip(action, -MAX_STEP_RAD, MAX_STEP_RAD)
        lower = np.array([chain.limits[n][0] for n in JOINT_NAMES])
        upper = np.array([chain.limits[n][1] for n in JOINT_NAMES])
        q = np.clip(q + clipped, lower, upper)
        tcp = chain.tcp_position(dict(zip(JOINT_NAMES, q)))
        if np.linalg.norm(target - tcp) <= tol_m:
            return True
    return False


def generate_tasks(chain, seed, count, *, start_rest_z=BLOCK_REST_Z):
    """固定タスク集を生成する（生成手順も含めて決定的）。

    手順: 種から1候補ずつ「姿勢サンプル → 手先位置の (x, y) を
    静置中心高さ start_rest_z に置いたブロック位置」と「色」を引き、
    掴み位置が決め打ち方策で到達可能な候補だけを採用する（不採用の候補も
    乱数の消費は同じ順序で進む）。戻り値: (タスク列, 候補総数)。
    """
    rest_z = float(start_rest_z)
    rng = np.random.default_rng(seed)
    tasks = []
    candidates = 0
    while len(tasks) < count:
        candidates += 1
        cfg = sample_config(rng, chain)
        tcp = chain.tcp_position(cfg)
        color = COLORS[int(rng.integers(0, len(COLORS)))]
        block_pos = np.array([tcp[0], tcp[1], rest_z])
        if jt_reachable(chain, block_pos):
            tasks.append({'block_pos': block_pos, 'color': color})
    return tasks, candidates


def color_fields(task):
    """結果やエピソードの記録に写す色の欄を返す。

    zone_color はタスクにある場合だけ加える。
    """
    fields = {'color': task['color']}
    if 'zone_color' in task:
        fields['zone_color'] = task['zone_color']
    return fields


def tasks_to_jsonable(tasks):
    """タスク列を JSON 化する。zone_color・template_id はあるタスクだけ書き出す。"""
    rows = []
    for t in tasks:
        row = {'block_pos': [float(v) for v in t['block_pos']],
               'color': t['color']}
        if 'zone_color' in t:
            row['zone_color'] = t['zone_color']
        if 'template_id' in t:
            row['template_id'] = t['template_id']
        rows.append(row)
    return rows


def tasks_from_jsonable(data):
    """JSON の行をタスク列へ戻す。zone_color・template_id はある行だけ保持する。"""
    tasks = []
    for t in data:
        task = {'block_pos': np.array(t['block_pos'], dtype=float),
                'color': t['color']}
        if 'zone_color' in t:
            task['zone_color'] = t['zone_color']
        if 'template_id' in t:
            task['template_id'] = t['template_id']
        tasks.append(task)
    return tasks
