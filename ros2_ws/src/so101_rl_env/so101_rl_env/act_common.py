"""模倣学習 ACT の共通部品（特徴の対応付け・方策の観測づくり・判定）。

データセットでは対象物の観測を `observation.object_state`
（位置3＋色 one-hot 4）として記録した。一方 lerobot の ACT は、
画像がない場合の環境状態の入力として `observation.environment_state`
という名前を要求する（ACTConfig.validate_features が、画像か
環境状態のどちらかを必須とするため）。そこで学習・評価の入り口で
名前だけを付け替える。データセット本体は変更しない。

画像あり学習では、observation.images.* の image / video 特徴を
記録時のキーのまま使う。方策の特徴定義は (C, H, W) の順に揃え、
正規化にはデータセットに記録された画像の統計を使う。

方策への入力:
- observation.state: 関節状態 6
- observation.environment_state: 対象物の位置 3＋色 one-hot 4
方策の出力:
- action: 関節目標の 1 ステップ増分 6（データセットの記録どおり。
  PickPlaceEnv.step がそのまま受け取り、到達課題の環境と同じ
  丸め方をする）

相対ベクトルの追加（第10ラウンド準備の任意オプション）:
環境状態の末尾に「対象物の位置 − 手先の位置」の符号付き
ベクトル 3 を足して 10 次元にできる。手先の位置は既存の順運動学
（env.tcp()）を使う。既定では付けず、従来どおり 7 次元になる。

タスク状態特徴の追加（第19ラウンド段階Dの任意オプション）:
環境状態の末尾に「置き場への相対ベクトル 3＋保持フラグ 1＋
掴んでからの経過 1」の 5 次元を足せる。学習データ側では記録
された列から決定的に再導出し、評価・実行側では環境の状態
から同じ定義で計算する。既定では付けない。
"""

import json
from pathlib import Path

import numpy as np

from .env import MAX_STEP_RAD
from .pickplace import (COLORS, GRASP_TOL_M, GRIPPER_CLOSED_Q,
                        GRIPPER_CLOSED_THRESH, GRIPPER_OPEN_Q,
                        GRIPPER_OPEN_THRESH, MAX_STEPS, PLACE_RADIUS_M,
                        ZONES)

DATASET_OBJECT_KEY = 'observation.object_state'
POLICY_ENV_KEY = 'observation.environment_state'
STATE_KEY = 'observation.state'
ACTION_KEY = 'action'
IMAGE_KEY_PREFIX = 'observation.images.'

STATE_DIM = 6
OBJECT_DIM = 7
ACTION_DIM = 6
RELATIVE_DIM = 3
RELATIVE_NAMES = ['object_minus_tcp_x', 'object_minus_tcp_y',
                  'object_minus_tcp_z']

# 関節の並び（ID 1〜6: pan, shoulder lift, elbow flex, wrist flex,
# wrist roll, gripper）の中で、グリッパ次元のインデックス。
GRIPPER_DIM = 5


EXEC_RULES_VERSION = 'exec-rules-v1'
REOPEN_MAX_STEPS = 100


def add_exec_rule_arguments(parser):
    parser.add_argument('--close-gate-radius', type=float,
                        help='閉じ指令を許す観測上の距離 [m]')
    parser.add_argument('--reopen-after-miss', action='store_true',
                        help='空振りを観測したらグリッパを開き直す')


def make_exec_rule_controller(config, *, include_relative, include_task_state,
                              drop_place, absolute_actions, close_head_enabled):
    """観測の並びと実行方式を検証して、実行規則を組み立てる。"""
    gate_radius = config['gate_radius']
    reopen = config['reopen']
    if gate_radius is not None or reopen:
        if absolute_actions:
            raise SystemExit('実行規則と --absolute-actions は併用できません')
        if close_head_enabled:
            raise SystemExit('実行規則と分類ヘッド付き実行は併用できません')
    if gate_radius is not None and not include_relative:
        raise SystemExit('--close-gate-radius には相対ベクトルの観測が必要です')
    if reopen and not include_task_state:
        raise SystemExit('--reopen-after-miss には保持フラグを含むタスク状態特徴が必要です')

    hold_index = (OBJECT_DIM + (RELATIVE_DIM if include_relative else 0)
                  + (0 if drop_place else PLACE_RELATIVE_DIM))
    return ExecRuleController(gate_radius, reopen, OBJECT_DIM, hold_index)


class ExecRuleController:
    """行動前の観測で介入を更新し、実行するグリッパ増分を決める。"""

    def __init__(self, gate_radius: float | None, reopen: bool,
                 rel_start: int, hold_index: int):
        self.gate_radius = gate_radius
        self.reopen = reopen
        self.rel_start = rel_start
        self.hold_index = hold_index
        self.reset()

    def reset(self):
        self._previous_gripper = None
        self._intervening = False
        self.suppressed_steps = 0
        self.activations = 0
        self.cap_hits = 0
        self.intervention_steps_total = 0
        self.last_suppressed = False
        self.last_intervening = False

    def observe(self, env_state, joint_state) -> bool:
        """行動選択の直前に呼び、ACT チャンクを破棄するか返す。"""
        if not self.reopen:
            return False

        gripper = joint_state[GRIPPER_DIM]
        # float32 の観測でも、しきい値と同じ値として比較する。
        threshold_type = np.result_type(np.asarray(gripper).dtype, np.float32).type
        closed = threshold_type(GRIPPER_CLOSED_THRESH)
        opened = threshold_type(GRIPPER_OPEN_THRESH)
        previous = self._previous_gripper
        self._previous_gripper = gripper

        if self._intervening:
            if gripper <= opened:
                self._intervening = False
                return True
            if self.intervention_steps_total >= REOPEN_MAX_STEPS:
                self._intervening = False
                self.cap_hits += 1
                return True
        elif (self.activations == 0 and previous is not None
              and previous < closed <= gripper
              and env_state[self.hold_index] == 0):
            self._intervening = True
            self.activations += 1
            return True
        return False

    def apply(self, env_state, action):
        """上書きが必要な場合は、元の行動を保持して変更した値を返す。"""
        self.last_suppressed = False
        self.last_intervening = self._intervening
        if self._intervening:
            self.intervention_steps_total += 1
            increment = -MAX_STEP_RAD
        elif self.gate_radius is not None and action[GRIPPER_DIM] > 0:
            relative = env_state[self.rel_start:self.rel_start + RELATIVE_DIM]
            distance = np.linalg.norm(relative)
            if not distance > distance.dtype.type(self.gate_radius):
                return action
            self.suppressed_steps += 1
            self.last_suppressed = True
            increment = 0.0
        else:
            return action
        action = np.array(action, copy=True)
        action[GRIPPER_DIM] = increment
        return action


def action_dim_weights(action_dim, gripper_dim, gripper_weight):
    """次元ごとの損失重み。グリッパ次元だけ gripper_weight、他は 1。

    第2ラウンドの事前登録（事前登録記録（ミラーには含めない））で固定した
    対策Aの重みを組み立てるための純粋関数。
    """
    weights = np.ones(action_dim, dtype=np.float64)
    weights[gripper_dim] = float(gripper_weight)
    return weights


def weighted_l1(abs_err, valid_mask, weights):
    """重み付き平均絶対誤差（学習ループの torch 実装と同じ式）。

    abs_err: (..., D) の絶対誤差。valid_mask: (..., 1) の有効マスク
    （1 が有効）。weights: (D,) の次元ごとの重み。分母も重みで
    割るため、重みがすべて 1 のときは通常の平均絶対誤差と一致する。
    """
    abs_err = np.asarray(abs_err, dtype=np.float64)
    mask = np.broadcast_to(np.asarray(valid_mask, dtype=np.float64),
                           abs_err.shape)
    w = np.broadcast_to(np.asarray(weights, dtype=np.float64),
                        abs_err.shape)
    denom = float((mask * w).sum())
    if denom <= 0.0:
        return 0.0
    return float((abs_err * mask * w).sum() / denom)


# 区間の識別子（第3ラウンドのフレーム重みと区間別 L1 の記録用）
SEGMENT_OTHER = 0
SEGMENT_APPROACH = 1  # 寄せ最終＋掴み
SEGMENT_POSTGRASP = 2  # 掴んだ後

# グリッパの閉指令・閉状態の判定（第3ラウンドの事前登録の定義）
GRIPPER_CLOSE_EPS = 1e-6
GRIPPER_CLOSED_THRESHOLD = 0.8


def find_grasp_events(gripper_action, gripper_state):
    """1エピソード分のグリッパ行動・状態から区間の境界を探す。

    戻り値は (close_start, closed_start, open_start)。見つからない
    ものは None。定義は第3ラウンドの事前登録（docs/so101/
    事前登録記録）どおり:
    - close_start: グリッパの行動が初めて正（> 1e-6）になる
      フレーム
    - closed_start: グリッパの状態が初めて 0.8 以上になる
      フレーム（掴み成立の目安）
    - open_start: closed_start 以降でグリッパの行動が初めて
      負（< -1e-6）になるフレーム
    """
    ga = np.asarray(gripper_action, dtype=float)
    gs = np.asarray(gripper_state, dtype=float)
    close_start = next(
        (t for t in range(len(ga)) if ga[t] > GRIPPER_CLOSE_EPS), None)
    closed_start = next(
        (t for t in range(len(gs))
         if gs[t] >= GRIPPER_CLOSED_THRESHOLD), None)
    open_start = None
    if closed_start is not None:
        open_start = next(
            (t for t in range(closed_start, len(ga))
             if ga[t] < -GRIPPER_CLOSE_EPS), None)
    return close_start, closed_start, open_start


def build_frame_weight_table(episode_index, frame_index,
                             gripper_action, gripper_state,
                             action_dim, gripper_dim,
                             approach_frames=50, approach_weight=3.0,
                             postgrasp_weight=2.0, postgrasp_tail=30):
    """全フレーム分の (フレーム重み, 区間) を組み立てる。

    入力はデータセットの列で、行の並びはそのまま返す。
    フレーム重みは (行数, action_dim) で既定はすべて 1。
    寄せ最終＋掴み区間 [close_start - approach_frames,
    closed_start] ではアーム次元（gripper_dim 以外）へ
    approach_weight、掴んだ後区間 (closed_start,
    open_start + postgrasp_tail] では全次元へ postgrasp_weight
    を入れる（第3ラウンドの事前登録の対策A・B）。区間は
    (行数,) の整数で SEGMENT_* のいずれか。掴みの境界が
    見つからないエピソードは重み 1・区間 OTHER のままにする。
    """
    ep = np.asarray(episode_index)
    fi = np.asarray(frame_index)
    ga = np.asarray(gripper_action, dtype=float)
    gs = np.asarray(gripper_state, dtype=float)
    n = len(ep)
    weights = np.ones((n, action_dim), dtype=np.float64)
    segments = np.zeros(n, dtype=np.int64)
    arm_dims = [d for d in range(action_dim) if d != gripper_dim]
    for e in sorted(set(ep.tolist())):
        rows = np.where(ep == e)[0]
        rows = rows[np.argsort(fi[rows])]
        close_start, closed_start, open_start = find_grasp_events(
            ga[rows], gs[rows])
        if close_start is None or closed_start is None:
            continue
        a0 = max(0, close_start - approach_frames)
        for t in range(a0, closed_start + 1):
            weights[rows[t], arm_dims] *= approach_weight
            segments[rows[t]] = SEGMENT_APPROACH
        end = ((open_start + postgrasp_tail) if open_start is not None
               else len(rows) - 1)
        end = min(end, len(rows) - 1)
        for t in range(closed_start + 1, end + 1):
            weights[rows[t], :] *= postgrasp_weight
            segments[rows[t]] = SEGMENT_POSTGRASP
    return weights, segments


def chunk_slice(values, start, length, fill):
    """(行数, ...) の表から、開始位置の chunk 分を切り出す。

    表の終わりを超えた分は fill で埋める（行動チャンクの
    パディング部分に対応し、その部分は損失ではマスクされる）。
    """
    arr = np.asarray(values)
    out = np.full((length,) + arr.shape[1:], fill, dtype=arr.dtype)
    avail = max(0, min(length, len(arr) - int(start)))
    if avail > 0:
        out[:avail] = arr[int(start):int(start) + avail]
    return out


def image_feature_keys(features):
    """データセットの画像特徴キーをソートして返す。"""
    return sorted(
        key for key, feature in features.items()
        if key.startswith(IMAGE_KEY_PREFIX)
        and feature.get('dtype') in ('image', 'video')
    )


def policy_image_array(rgb):
    """描画した RGB 画像を方策入力の (C, H, W)、0〜1 に変換する。"""
    rgb = np.asarray(rgb)
    if rgb.ndim != 3 or rgb.shape[2] != 3:
        raise ValueError('RGB 画像の形は (H, W, 3) である必要があります')
    return rgb.transpose(2, 0, 1).astype(np.float32) / 255.0


def checkpoint_image_keys(input_features):
    """チェックポイントの画像特徴キーをソートして返す。"""
    return sorted(key for key in input_features
                  if key.startswith(IMAGE_KEY_PREFIX))


def image_policy_shape(feature):
    """画像特徴の形を方策の (C, H, W) の順で返す。"""
    shape = tuple(feature['shape'])
    names = feature.get('names') or ()
    axes = ('channels', 'height', 'width')
    if all(axis in names for axis in axes):
        return tuple(shape[names.index(axis)] for axis in axes)
    if len(shape) == 3 and shape[-1] in (1, 3, 4):
        return (shape[2], shape[0], shape[1])
    return shape


def image_stats(dataset):
    """画像特徴の統計を、renamed_stats と同じ形で返す。"""
    import torch

    stats = dataset.meta.stats
    return {
        key: {k: torch.as_tensor(np.asarray(v)).float()
              for k, v in stats[key].items()}
        for key in image_feature_keys(dataset.meta.features)
        if key in stats
    }


def renamed_stats(dataset):
    """データセットの統計を、名前付け替え後の特徴名で返す。

    学習時と評価時で同じ統計（正規化の基準）を共有するためのもの。
    対象は方策が使う 3 特徴のみ。
    """
    import torch

    stats = {}
    for key, value in dataset.meta.stats.items():
        if key == DATASET_OBJECT_KEY:
            key = POLICY_ENV_KEY
        if key in (STATE_KEY, POLICY_ENV_KEY, ACTION_KEY):
            stats[key] = {
                k: torch.as_tensor(np.asarray(v)).float()
                for k, v in value.items()
            }
    return stats


# -- 行動の絶対関節角化（第19ラウンド段階B） --------------------------------
#
# 現行の行動は「関節目標の 1 ステップ増分」で、実行時に積分される。
# 絶対関節角化では、フレーム t の行動を「そのフレームの観測関節
# 状態＋記録された増分」＝目標関節角そのものとして扱う。データ
# セット本体は作り替えず、学習・評価の入り口ラッパと統計の付け
# 替えだけで変換する（相対ベクトルの前例と同じ方針）。設計は
# 事前登録記録（ミラーには含めない） の第19ラウンド段階Bの事前登録どおり。


def absolute_action_table(states, actions):
    """各フレームの絶対行動（観測関節状態＋記録された増分）を返す。

    states・actions は (フレーム数, 次元数) で、戻り値も同じ形。
    計算は float64 で行う。絶対行動から観測関節状態を引くと元の
    増分に戻る（往復変換）。
    """
    states = np.asarray(states, dtype=np.float64)
    actions = np.asarray(actions, dtype=np.float64)
    return states + actions


def feature_stats(values):
    """lerobot の統計形式（min・max・mean・std・q01・q99・count）。

    values は (フレーム数, 次元数)。count だけ (1,) で、それ以外は
    (次元数,) を返す。データセットの meta/stats.json と同じ並び。
    """
    values = np.asarray(values, dtype=np.float64)
    return {
        'min': values.min(axis=0),
        'max': values.max(axis=0),
        'mean': values.mean(axis=0),
        'std': values.std(axis=0),
        'q01': np.quantile(values, 0.01, axis=0),
        'q99': np.quantile(values, 0.99, axis=0),
        'count': np.array([len(values)]),
    }


def absolute_action_stats(dataset):
    """データセットの絶対行動の統計を、renamed_stats と同じ形で返す。

    絶対化した行動についてデータセット全体で再計算した統計で、
    renamed_stats の ACTION_KEY の項目へ付け替えて使う。
    """
    import torch

    hf = dataset.hf_dataset
    table = absolute_action_table(hf[STATE_KEY], hf[ACTION_KEY])
    return {k: torch.as_tensor(np.asarray(v)).float()
            for k, v in feature_stats(table).items()}


def absolute_chunk_rows(start, chunk_len, last_row):
    """絶対行動テーブルから行動チャンクを取り出す行番号の並び。

    チャンクは start から chunk_len 行ぶん。エピソードの末尾
    （last_row）を超える分は末尾の行で埋める（パディング部分に
    対応し、その部分は損失ではマスクされる）。
    """
    rows = int(start) + np.arange(int(chunk_len))
    return np.minimum(rows, int(last_row))


def episode_last_rows(episode_index):
    """エピソード番号 → そのエピソードの最終行の通し番号。

    行の並びはデータセットの列の並び（エピソードごとに連続）で
    ある前提で、最後に現れた位置を採る。
    """
    last = {}
    for pos, e in enumerate(np.asarray(episode_index).tolist()):
        last[int(e)] = pos
    return last


def delta_from_absolute(action_abs, q):
    """絶対角の行動を、現在の関節状態からの増分へ変換する。

    実行側で方策の出力（絶対角）を環境へ渡すときに使う。環境側
    の丸め（増分のクリップと関節リミット）は従来どおり環境が
    行う。
    """
    return (np.asarray(action_abs, dtype=float)
            - np.asarray(q, dtype=float))


# -- 観測へのタスク状態特徴の追加（第19ラウンド段階D） --------------------
#
# 環境状態の末尾へ、タスクの状態を表す5次元（置き場への相対
# ベクトル3・保持フラグ1・掴んでからの経過1）を追加して15次元
# にする。データセット本体は作り替えず、学習・評価の入り口
# ラッパと統計の付け替えだけで対応する（相対ベクトル・絶対
# 関節角化の前例と同じ方針）。設計は 事前登録記録（ミラーには含めない）
# の第19ラウンド段階Dの事前登録どおり。

TASK_STATE_DIM = 5
PLACE_RELATIVE_DIM = 3
TASK_STATE_NAMES = ['place_minus_object_x', 'place_minus_object_y',
                    'place_minus_object_z', 'attached_flag',
                    'grasp_elapsed']
GRASP_ELAPSED_CAP_STEPS = 200


def derive_attached(gripper_state, rel_dist):
    """1エピソード分の記録列から付着フラグ列を再導出する。

    gripper_state はフレームごとのグリッパ状態、rel_dist は
    フレームごとの対象物と手先の距離（相対ベクトルの大きさ）。
    PickPlaceEnv.step の付着遷移をフレーム換算した再帰で、
    付着の開始は「前フレームで閉しきい値未満・当フレームで
    以上、かつ当フレームの距離が掴み許容以下」のフレーム、
    付着の終了は「付着中に前フレームで開しきい値超・当
    フレームで以下」のフレームとする。戻り値は bool の
    (フレーム数,)。
    """
    gs = np.asarray(gripper_state, dtype=np.float64)
    dist = np.asarray(rel_dist, dtype=np.float64)
    attached = np.zeros(len(gs), dtype=bool)
    for t in range(1, len(gs)):
        if (not attached[t - 1]
                and gs[t - 1] < GRIPPER_CLOSED_THRESH
                and gs[t] >= GRIPPER_CLOSED_THRESH
                and dist[t] <= GRASP_TOL_M):
            attached[t] = True
        elif (attached[t - 1]
                and gs[t - 1] > GRIPPER_OPEN_THRESH
                and gs[t] <= GRIPPER_OPEN_THRESH):
            attached[t] = False
        else:
            attached[t] = attached[t - 1]
    return attached


def grasp_elapsed(attached, cap_steps=GRASP_ELAPSED_CAP_STEPS):
    """付着フラグ列から「掴んでからの経過」（正規化済み）を作る。

    付着が初めて真になるフレームを g とし、フレーム t では
    min(t − g, cap_steps) / cap_steps。付着前は 0 とし、
    離した後も数え続ける（0 へは戻さない）。
    """
    att = np.asarray(attached, dtype=bool)
    out = np.zeros(len(att), dtype=np.float64)
    idx = np.nonzero(att)[0]
    if len(idx):
        g = int(idx[0])
        steps = np.arange(len(att)) - g
        out[g:] = (np.minimum(steps[g:], int(cap_steps))
                   / float(cap_steps))
    return out


def load_episode_records(dataset):
    """データセットのエピソード記録を返す。

    記録は dataset.root の collection_summary.json の episodes。
    ファイルや episodes がない場合は None。
    """
    root = getattr(dataset, 'root', None)
    if root is None:
        return None
    path = Path(root) / 'collection_summary.json'
    if not path.is_file():
        return None
    with path.open(encoding='utf-8') as source:
        return json.load(source).get('episodes')


def build_task_state_table(episode_index, frame_index, gripper_state,
                           object_state, drop_place=False,
                           episodes=None):
    """全フレーム分のタスク状態特徴（5列、削減時は2列）を組み立てる。

    object_state はデータセットの列（対象物位置3＋色 one-hot
    4＋相対ベクトル3の10次元）。episodes はエピソード記録
    （collection_summary.json の episodes）の列で、
    episode_index の番号で引く。置き場への相対ベクトルは、
    記録に zone_color があればその色、なければ色 one-hot から
    復元した対象色の ZONES から計算する。保持フラグ
    と経過はエピソードごとに derive_attached / grasp_elapsed
    で導出する。入力はデータセットの列で、行の並びはそのまま
    返す。
    """
    ep = np.asarray(episode_index)
    fi = np.asarray(frame_index)
    gs = np.asarray(gripper_state, dtype=np.float64)
    obj = np.asarray(object_state, dtype=np.float64)
    n = len(ep)
    table = np.zeros((n, TASK_STATE_DIM), dtype=np.float64)
    zones = np.array([ZONES[c] for c in COLORS], dtype=np.float64)
    color_idx = np.argmax(obj[:, 3:7], axis=1)
    table[:, 0:3] = zones[color_idx] - obj[:, 0:3]
    has_zone = any('zone_color' in record for record in episodes or ())
    rel_dist = np.linalg.norm(obj[:, 7:10], axis=1)
    for e in sorted(set(ep.tolist())):
        rows = np.where(ep == e)[0]
        rows = rows[np.argsort(fi[rows])]
        if has_zone:
            if int(e) >= len(episodes):
                raise ValueError(f'エピソード {int(e)} の記録がありません')
            record = episodes[int(e)]
            if 'zone_color' in record:
                zone = ZONES[record['zone_color']]
                table[rows, 0:3] = zone - obj[rows, 0:3]
        att = derive_attached(gs[rows], rel_dist[rows])
        table[rows, 3] = att.astype(np.float64)
        table[rows, 4] = grasp_elapsed(att)
    return table[:, PLACE_RELATIVE_DIM:] if drop_place else table


def extended_env_table(dataset, drop_place=False):
    """データセットの環境状態を15次元（削減時は12次元）へ拡張する。

    先頭はデータセットの observation.object_state そのまま
    （10次元）で、末尾に build_task_state_table の特徴を連結する。
    """
    hf = dataset.hf_dataset
    obj = np.asarray(hf[DATASET_OBJECT_KEY], dtype=np.float64)
    task = build_task_state_table(
        hf['episode_index'], hf['frame_index'],
        np.asarray(hf[STATE_KEY], dtype=np.float64)[:, GRIPPER_DIM],
        obj, drop_place=drop_place,
        episodes=load_episode_records(dataset))
    return np.concatenate([obj, task], axis=1)


def task_state_env_stats(dataset, drop_place=False):
    """拡張した環境状態の統計を、renamed_stats と同じ形で返す。

    拡張した環境状態についてデータセット全体で
    再計算した統計で、renamed_stats の POLICY_ENV_KEY の
    項目へ付け替えて使う。
    """
    import torch

    table = extended_env_table(dataset, drop_place=drop_place)
    return {k: torch.as_tensor(np.asarray(v)).float()
            for k, v in feature_stats(table).items()}


def env_mode_from_shape(shape, drop_place=False):
    """方策の環境状態の形から (相対ベクトル, タスク状態) の要否を返す。

    基準の7次元に、相対ベクトル（+3）とタスク状態特徴（+5、削減時は+2）の
    有無の組み合わせで決まる。
    """
    shape = tuple(shape)
    task_dim = TASK_STATE_DIM - (PLACE_RELATIVE_DIM if drop_place else 0)
    for rel in (False, True):
        for ts in (False, True):
            dim = (OBJECT_DIM + (RELATIVE_DIM if rel else 0)
                   + (task_dim if ts else 0))
            if shape == (dim,):
                return rel, ts
    raise ValueError(f'未対応の環境状態の形です: {shape}')


def place_relative_vector(env):
    """置き場中心から対象物への符号付きベクトル（置き場中心 − 対象物位置）。"""
    return np.asarray(env.target_zone() - env.object_pos,
                      dtype=np.float32)


class GraspElapsedTracker:
    """観測ごとに付着状態を受け取り、掴んでからの経過を返す。

    付着が初めて真になった観測の通し番号を g とし、その
    観測から min(通し番号 − g, cap_steps) / cap_steps を
    返す。付着前は 0 とし、離した後も数え続ける。
    grasp_elapsed（学習データ側の導出）と定義を一致させる。
    reset() で初期化する。
    """

    def __init__(self, cap_steps=GRASP_ELAPSED_CAP_STEPS):
        self.cap_steps = int(cap_steps)
        self.reset()

    def reset(self):
        self.count = 0
        self.grasp_index = None

    def observe(self, attached):
        """この観測の経過の値を返し、内部の数え上げを進める。"""
        if attached and self.grasp_index is None:
            self.grasp_index = self.count
        if self.grasp_index is None:
            value = 0.0
        else:
            value = (min(self.count - self.grasp_index,
                         self.cap_steps) / float(self.cap_steps))
        self.count += 1
        return value


def task_state_features(env, tracker, drop_place=False):
    """PickPlaceEnv の現在状態からタスク状態特徴（5次元、削減時は2次元）を作る。

    tracker.observe は観測ごとに1回だけ呼ぶこと（経過の
    数え上げが進むため）。
    """
    place = None if drop_place else place_relative_vector(env)
    grasp = np.array([1.0 if env.attached else 0.0,
                      tracker.observe(bool(env.attached))], dtype=np.float32)
    return grasp if drop_place else np.concatenate([place, grasp])


def relative_vector(env):
    """手先から対象物への符号付きベクトル（対象物位置 − 手先位置）。"""
    return np.asarray(env.object_pos - env.tcp(), dtype=np.float32)


def include_relative_from_shape(shape):
    """方策の環境状態の形から、相対ベクトルの要否を決める。"""
    shape = tuple(shape)
    if shape == (OBJECT_DIM,):
        return False
    if shape == (OBJECT_DIM + RELATIVE_DIM,):
        return True
    raise ValueError(f'未対応の環境状態の形です: {shape}')


def dataset_object_shape(base_ds):
    """データセットの対象物観測の形を tuple で返す。"""
    return tuple(base_ds.meta.features[DATASET_OBJECT_KEY]['shape'])


def object_state(env, include_relative=False, task_state=None):
    """PickPlaceEnv の現在状態から対象物観測（位置3＋色 one-hot 4）を作る。

    include_relative が True のときは末尾に相対ベクトル 3 を連結する。
    task_state（タスク状態特徴）が渡されたときは、さらに末尾へ
    連結する（第19ラウンド段階D）。
    """
    onehot = np.zeros(len(COLORS), dtype=np.float32)
    onehot[COLORS.index(env.color)] = 1.0
    parts = [np.asarray(env.object_pos, dtype=np.float32), onehot]
    if include_relative:
        parts.append(relative_vector(env))
    if task_state is not None:
        parts.append(np.asarray(task_state, dtype=np.float32))
    return np.concatenate(parts)


def policy_observation(env, include_relative=False, task_state=None):
    """方策へ渡す生の観測（正規化前、numpy float32）。"""
    return {
        STATE_KEY: np.asarray(env.q, dtype=np.float32),
        POLICY_ENV_KEY: object_state(env, include_relative,
                                     task_state=task_state),
    }


def judge_rollout(env, task, ever_attached):
    """学習した方策の実行結果を、事前登録案の成功判定で判定する。

    成功: 持ち上げの条件（5 cm 以上を 1 秒）を満たし、制限時間内に
    離し終え、最後の対象物位置がその色の置き場の中心から
    半径 PLACE_RADIUS_M 以内にあること（色の一致は、置き場が
    色ごとに決まっているため、この条件に含まれる）。

    失敗の分類（最初に欠けた条件で1つに決める。先生役のような
    段階の区切りが方策の実行には無いため、掴めたかどうかは
    実行中の観測から数える）:
    grasp（最後まで掴めなかった）/ lift（掴んだが持ち上げの
    条件を満たせなかった）/ timeout（制限時間内に離せなかった）/
    color（別の色の置き場の範囲内に置いた）/ place（置き損ね）。
    """
    zone = ZONES[task['color']]
    placed = np.asarray(env.object_pos, dtype=float)
    dist = float(np.hypot(placed[0] - zone[0], placed[1] - zone[1]))
    success = bool(env.released and env.lift_achieved
                   and dist <= PLACE_RADIUS_M)
    if success:
        stage = None
    elif not ever_attached:
        stage = 'grasp'
    elif not env.lift_achieved:
        stage = 'lift'
    elif not env.released:
        stage = 'timeout'
    else:
        stage = 'place'
        for color, center in ZONES.items():
            if color == task['color']:
                continue
            if np.hypot(placed[0] - center[0],
                        placed[1] - center[1]) <= PLACE_RADIUS_M:
                stage = 'color'
                break
    return {'success': success,
            'failure_stage': stage,
            'steps': env.steps,
            'lift_achieved': bool(env.lift_achieved),
            'object_pos': [float(v) for v in placed],
            'placed_distance_m': dist if env.released else None}


def judge_rollout_zone(env, task, ever_attached):
    """指定置き場（zone_color）つきの拡張タスクの成功判定。

    VLA-2 の事前登録（事前登録記録（ミラーには含めない））の定義で、
    制限時間 30 秒（MAX_STEPS = 1500 ステップ）以内に、掴んで
    0.05 m 以上持ち上げた状態が 1 秒以上続き、離し終えた時点で
    対象物が指定置き場の中心から半径 PLACE_RADIUS_M 以内なら
    成功。指定置き場は task['zone_color']（省略時は color）。

    失敗の分類は judge_rollout と同じ順で 1 つに決める:
    grasp / lift / timeout /
    color（指定と異なる置き場の範囲内に置いた。対象物と同色の
    置き場でも指定外ならこれに当たる。段階名とファネルの位置は
    judge_rollout・先生役の color を引き継ぐ）/
    place（どの置き場の範囲にも入らない置き損ね）。

    戻り値のキーは judge_rollout と同じ。
    """
    zone_color = task.get('zone_color', task['color'])
    zone = ZONES[zone_color]
    placed = np.asarray(env.object_pos, dtype=float)
    dist = float(np.hypot(placed[0] - zone[0], placed[1] - zone[1]))
    in_time = env.steps <= MAX_STEPS
    success = bool(env.released and env.lift_achieved and in_time
                   and dist <= PLACE_RADIUS_M)
    if success:
        stage = None
    elif not ever_attached:
        stage = 'grasp'
    elif not env.lift_achieved:
        stage = 'lift'
    elif not env.released or not in_time:
        stage = 'timeout'
    else:
        stage = 'place'
        for color, center in ZONES.items():
            if color == zone_color:
                continue
            if np.hypot(placed[0] - center[0],
                        placed[1] - center[1]) <= PLACE_RADIUS_M:
                stage = 'color'
                break
    return {'success': success,
            'failure_stage': stage,
            'steps': env.steps,
            'lift_achieved': bool(env.lift_achieved),
            'object_pos': [float(v) for v in placed],
            'placed_distance_m': dist if env.released else None}


def judge_rollout_for_task(env, task, ever_attached):
    """タスクに応じた成功判定を選んで実行する（評価の入口が使う）。

    zone_color が color と異なるタスクは judge_rollout_zone、
    それ以外（省略または同色）は従来の judge_rollout で判定する。
    """
    if task.get('zone_color', task['color']) != task['color']:
        return judge_rollout_zone(env, task, ever_attached)
    return judge_rollout(env, task, ever_attached)


# -- 分類ヘッド（第11ラウンド段階B） ------------------------------------------

def build_close_label_table(episode_index, frame_index,
                            gripper_action, gripper_state):
    """全フレーム分の「グリッパ目標状態が閉か」のラベルを組み立てる。

    第11ラウンド段階Bの事前登録（事前登録記録（ミラーには含めない））どおり、
    エピソードごとに find_grasp_events で (close_start,
    closed_start, open_start) を求め、フレーム t のラベルは
    close_start ≤ t < open_start のとき 1、それ以外は 0 とする
    （open_start が無ければ末尾まで 1、close_start が無ければ
    全て 0）。入力はデータセットの列で、行の並びはそのまま返す
    （戻り値は float32 の (行数,)）。
    """
    ep = np.asarray(episode_index)
    fi = np.asarray(frame_index)
    ga = np.asarray(gripper_action, dtype=float)
    gs = np.asarray(gripper_state, dtype=float)
    labels = np.zeros(len(ep), dtype=np.float32)
    for e in sorted(set(ep.tolist())):
        rows = np.where(ep == e)[0]
        rows = rows[np.argsort(fi[rows])]
        close_start, _, open_start = find_grasp_events(
            ga[rows], gs[rows])
        if close_start is None:
            continue
        end = open_start if open_start is not None else len(rows)
        for t in range(close_start, end):
            labels[rows[t]] = 1.0
    return labels


def close_label_pos_weight(labels):
    """BCE の pos_weight（負/正比を [1, 20] に切り詰めた値）。

    正例が無い場合は 1.0 を返す。
    """
    labels = np.asarray(labels, dtype=np.float64)
    pos = float((labels > 0.5).sum())
    neg = float((labels <= 0.5).sum())
    if pos <= 0.0:
        return 1.0
    return float(min(20.0, max(1.0, neg / pos)))


class GripperGateController:
    """分類ヘッドの確率に対するヒステリシス付きの閉じ判定。

    第11ラウンド段階Bの事前登録どおり: 現在の目標が開で
    確率 p ≥ theta_on なら閉へ、閉で p ≤ theta_off なら開へ
    切り替える。グリッパ増分は目標関節値（閉 = closed_q／
    開 = open_q）から clip(目標 − 現在値, ±max_step) で作る
    （教師のグリッパ保持と同じ作り方）。エピソード開始時は
    開とし、reset() で初期化する。
    """

    def __init__(self, theta_on=0.6, theta_off=0.4,
                 open_q=GRIPPER_OPEN_Q, closed_q=GRIPPER_CLOSED_Q,
                 max_step=MAX_STEP_RAD):
        self.theta_on = float(theta_on)
        self.theta_off = float(theta_off)
        self.open_q = float(open_q)
        self.closed_q = float(closed_q)
        self.max_step = float(max_step)
        self.closed_target = False

    def reset(self):
        self.closed_target = False

    def update(self, prob, q_gripper):
        """確率と現在のグリッパ値から、このステップの増分を返す。"""
        p = float(prob)
        if not self.closed_target and p >= self.theta_on:
            self.closed_target = True
        elif self.closed_target and p <= self.theta_off:
            self.closed_target = False
        target = self.closed_q if self.closed_target else self.open_q
        return float(np.clip(target - float(q_gripper),
                             -self.max_step, self.max_step))
