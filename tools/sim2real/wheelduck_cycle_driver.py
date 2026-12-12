#!/usr/bin/env python3
"""WheelDuck 統合シーンのピックサイクルドライバ（ROS 経由）。

床の PickObject_Cube40 を掴んでデッキの荷台トレイへ載せる1サイクルを、
/joint_commands の直接指令（20 Hz ストリーム）で実行する。
手先目標は so101_rl_env の Chain（URDF の FK/ヤコビアン）で数値 IK を解く。
掴み位置は実測で確定した口の中心オフセット（TCP 系、開度 0.5 のアプローチ値）
を使い、接続は Unity 側の把持接続（近接時の FixedJoint）が担う。

フェーズと /clock 時刻を OUT_DIR/phases.json に、結果を pick_results.json に書く。

環境変数: WD_OUT_CONTAINER（結果の出力先）、WD_CSV / WD_EVENTS（試行ランナーの
時系列 CSV とイベント記録の読み元）。

W2＋W3 の試行ドライバ（eval/wheelduck-w2w3-run2/wd_pick.py）をリポジトリへ
取り込んだもの。取り込みにあわせて次の2件の改善を入れている。
  A2: 配置の姿勢を公称姿勢に固定する。保持オフセットの世界変換を
    mode='z' の IK 解の FK 姿勢ではなく公称姿勢で行い、配置の leg も公称姿勢の
    full 指定で解く（mode='z' の軸まわり自由は配置では使わない）。
  B1: 解放手順の分離。配置高さで静止したままグリッパだけを開き、
    上昇は退避側の leg へ分離する（旧手順は開きながら上昇し、上昇分と解放
    タイミングのばらつきが落下量へ加算されていた）。
  A1: IK の収束改善。旧解法は位置と回転を1つの重み付き反復で
    解いており、反復が周期軌道に入って収束しないケースがあった（ready で
    残差 23.4 mm）。'z' モードは位置のみを先に収束させ、その後、位置を悪化
    させない範囲で z 軸方向を詰める2段階に分け、z 軸誤差の厳密なヤコビアン
    を使う。'full' モードは位置を 0.02 まで寄せてから混合反復に入り、重みの
    連続化とステップ受容で周期軌道を避ける（位置だけを先に収束させ切ると
    姿勢の流域を失うため）。あわせてシードを追加した。leg の許容値・収束
    条件の数値は変更していない。
  A3: 配置側の実測補正（反復化と姿勢込み補正）。到達側の
    誤差（成分C）は、関節静定誤差が実 TCP 位置の誤差になる分と、移動中の
    TCP 姿勢変化で保持オフセットの世界表現が回転する分からなり、並進
    delta の一回補正では吸収できない。配置アプローチの高さで、実測の
    対象物位置と TCP 姿勢から保持関係（TCP 本体系のオフセット）を
    再推定して配置目標を組み直し（1回目の補正）、以降は対象物位置の
    実測誤差の並進フィードバックで詰める。姿勢は再推定の実測系として
    取り込み、指令姿勢は A2 の公称のままにする（配置姿勢の実測姿勢
    誤差は IK の到達限界由来で、打ち消す指令姿勢は配置 leg を悪化
    させたため）。最大3回まで反復する（refine_place_target。掴み側
    センタリングと同じ形）。さらに配置高さまで降りた後にも、降下中の
    姿勢変化で生じる到達誤差を、解放直前の実測で同じ高さのまま詰める
    第2段を置く（refine_place_at_height、最大2回）。
  C1／C2: 中断時の扱いの定型化。保持・運搬中の leg が
    静定判定（0.012 rad、既存値）に届かず中断した場合、手作業の継続
    スクリプトに頼らず、ドライバ内の定型フローで継続する
    （run_continuation）。継続は接続済み・保持中の状態から、接続
    イベントの実測の保持関係で配置目標を組み直し（A2）、配置側の
    実測補正（A3）を挟んで配置し、配置高さで解放する（B1）。継続側の
    配置 leg の静定は、試行11・12と run3〜run5 の継続で確立した
    0.03 rad を使う（本体の静定判定は変えない）。あわせて中断の記録
    （C2）として、中断点の leg 名・理由（IK 許容値超過か静定未達か）・
    IK 位置誤差・最終関節誤差・その leg の許容値と静定の閾値を
    pick_results.json の interruption に必ず残し、継続の経過と結果は
    continuation に残す。
  B4: 解放高さの見直し。B1 と A3 の実施後（run5 attempt3）の
    落下量 28.4 mm を試行記録から成分分解すると、設計分（配置目標中心と
    静止中心の高さの差）17.0 mm、配置到達誤差の z 成分 +1.7 mm、開動作中の
    対象物の変位 +9.7 mm（開き始めに 9〜14 mm 滑り落ちた後、顎の回転で
    持ち上がって切り離される。run4 attempt2・run5 attempt1/2 でも +8.1〜
    +9.7 mm と同程度）となった。設計分は RELEASE_DROP（解放時の追加の
    持ち上げ 15 mm）と静止時の沈み込み約 2 mm からなる。開動作中の変位への
    対処（開きながらの降下補償や配置目標そのものの扱い）と解放前の到達
    確認（B2）は手順の前提や新しい判定に関わるため分離し、ここでは
    RELEASE_DROP を 5 mm へ縮小する。配置高さで対象物の底面はトレイ床の
    物理上面から約 7 mm 上にあり、配置高さでの水平方向の実測補正（A3）の
    余地と、床で掴む場合と同じ TCP 相対形状になる指先の余地は残る。
    静定判定・駆動プロファイル・既存の物差しは変更していない。
  G対処: 開動作中の対象物の変位（成分G）への対処。
    案A（下降補償つき開動作）を採用した
    （2026-12-06）ことを受け、開動作と同期した下降補償を
    open_in_place へ入れる。開きながらアームを最大 RELEASE_DESCENT
    （10 mm）まで線形に下げ、顎の回転で対象物が持ち上がる分を
    打ち消す。切り離しは開度約 0.43 rad（開動作の進捗約 0.72）で
    起きるため、その時点の下降量は約 7.2 mm で、実測の成分G
    （+7.0〜+9.7 mm）と同程度になる。試行の判定の置き方は事前登録で固定した。RELEASE_DROP・静定判定・駆動プロファイル・既存の
    物差しは変更していない。
    正式採用（2026-12-07）: 試行（有効4件で成分G が事前登録の目安
    0 ± 3 mm の内側、落下量は土台 19.1／18.4 mm から 1.8〜10.5 mm）
    を受け、案Aを正式
    採用した。以降の解放は本手順を正式手順とし、落下量・成分G の
    比較の土台は補償ありの本手順側に置く（対処前の run6 の読みは
    経緯の記録として残る）。対象物の多様化の段階でも成分G の読み
    の記録は続ける。
  B2: 解放前の到達確認。本体経路・継続経路のどちらの
    解放でも、解放動作の開始直前に実測の対象物中心と配置目標
    （release_center）との到達誤差ノルムを閾値 0.05 m と照合し、
    位置のみで解放の可否を決める（事前登録で
    確定）。配置 leg の静定成否は条件に含めず、照合用に記録へ一緒に
    残す。不成立（閾値超過、および実測が得られない場合＝fail-closed）
    のときは解放へ進まず、対象物を保持したまま停止して、その
    attempt をサイクル未完了として記録する。落下量は記録のみで
    判定には使わない。静定判定・駆動プロファイル・既存の物差しは
    変更していない。
"""
import json
import math
import os
import sys
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import JointState

REPO_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..'))
sys.path.insert(0, os.path.join(REPO_ROOT, 'ros2_ws', 'src', 'so101_rl_env'))
from so101_rl_env.kinematics import load_chain, _axis_rotation  # noqa: E402

OUT_DIR = os.environ.get('WD_OUT_CONTAINER', '/eval/wheelduck-cycle')
JOINTS = ['shoulder_pan', 'shoulder_lift', 'elbow_flex', 'wrist_flex', 'wrist_roll', 'gripper']
ARM = JOINTS[:5]

# 搭載位置（wheelduck_integrated.launch.py の静的 TF と同じ値）
BASE_POS = np.array([-0.048, 0.0, 0.0536])
BASE_YAW = math.pi / 2.0
# 掴み幾何（実測、ROS の TCP 系）: 開度 0.5 アプローチ時の口の中心
MOUTH_APPROACH = np.array([-0.028, 0.0, -0.008])  # 開度 0.6 の口の中心（実測スライス）
# 保持時の対象物中心（閉じた状態の口の中心の公称値）
HELD_OFFSET = np.array([-0.018, 0.0, 0.008])  # 閉じ時に立方体が固定顎側へ寄った保持位置（実測の口形状から）
GRIP_OPEN = 0.6
GRIP_CLOSE = 0.0
GRIP_RELEASE = 0.6

OBJ_WORLD = np.array([0.03, 0.28, 0.02])          # Cube40 中心（ROS 世界系）
TRAY_CENTER_WORLD = np.array([0.055, 0.0, 0.0576])  # トレイ床上面の中心
RELEASE_DROP = 0.005                                # 解放時の追加の持ち上げ（B4 で 15 mm から縮小。根拠は docstring）
RELEASE_DESCENT = 0.010                             # 解放時の下降補償量（G対処。根拠は docstring）
RELEASE_GATE_THRESHOLD_M = 0.05                     # 解放前の到達確認（B2）の閾値。事前登録で確定した判定値

# 継続側の配置 leg の静定とタイムアウト（C1）。試行11・12と
# run3〜run5 の継続で確立した値。本体の静定判定（move_to の既定値
# 0.012 rad）は変更しない。
CONT_SETTLE_ERR = 0.03
CONT_TIMEOUT = 25.0


def Rz(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


R_MOUNT = Rz(BASE_YAW)
# 目標姿勢: 指の伸び方向（TCP +z）を世界の真下へ、開閉方向（TCP x）を車両前方へ。
# TCP 系の列ベクトル（x, y, z）を世界系で並べた回転行列。
R_TCP_WORLD = np.array([[1.0, 0.0, 0.0],
                        [0.0, -1.0, 0.0],
                        [0.0, 0.0, -1.0]])
R_TCP_BASE = R_MOUNT.T @ R_TCP_WORLD


def world_to_base(p_world):
    return R_MOUNT.T @ (p_world - BASE_POS)


def fk_full(chain, q):
    t = np.eye(4)
    for seg in chain._segments:
        t = t @ seg.origin
        if seg.revolute:
            t = t @ _axis_rotation(seg.axis, q.get(seg.name, 0.0))
    return t


def _rot_err(R, R_des):
    E = R_des @ R.T
    tr = float(np.clip((np.trace(E) - 1.0) / 2.0, -1.0, 1.0))
    ang = math.acos(tr)
    if ang < 1e-9:
        return np.zeros(3)
    axis = np.array([E[2, 1] - E[1, 2], E[0, 2] - E[2, 0], E[1, 0] - E[0, 1]]) / (2.0 * math.sin(ang))
    return axis * ang


def _rot_weight(ep_norm):
    """'full' の段階B'で使う回転項の重み。|ep| >= 0.03 で 0、<= 0.01 で 0.6、
    その間を smoothstep でつなぐ（旧実装の不連続な切替の連続化）。"""
    t = (0.03 - ep_norm) / 0.02
    t = min(1.0, max(0.0, t))
    return 0.6 * t * t * (3.0 - 2.0 * t)


def _ik_single(chain, q_seed, p_des, R_des, mode, iters=1200):
    """1シードの IK（A1: 収束改善）。

    旧実装は位置と回転を1つの重み付き反復で解いており、回転の重みの不連続な
    切替（|ep| = 0.02 を境に 0 / 0.6）もあって反復が周期軌道に入り、ready で
    残差 23.4 mm のまま収束しないケースがあった。A1 ではモード別に2段階に分ける。
      'z': 段階Aで位置のみを誤差が単調に減るステップだけ受容して収束させ、
        段階Bで位置を悪化させない範囲で z 軸方向を詰める。z 軸誤差には厳密な
        ヤコビアンを使う（旧実装は回転ヤコビアンの流用で z 軸誤差がほぼ
        減らなかった）。判定されるのは位置なので、位置を最後まで優先する。
      'full': 段階A'で位置のみを |ep| < 0.02 まで寄せ（旧実装の重み切替点と
        同じ水準）、段階B'で位置と姿勢の混合反復を続ける。重みは連続化し、
        ステップ受容（現在点の重みで測ったコストが下がる場合だけ採用）と
        最良反復の返却で周期軌道に入らないようにする。位置だけを先に
        収束させ切ると姿勢の流域を失い、把持姿勢が反転する解に落ちるため、
        'full' ではこの形にする。
    収束条件の数値（位置 1.5 mm、姿勢 'full' 0.01 / 'z' 0.017）と leg 側の
    許容値は変更していない。
    """
    limits = chain.limits
    q = {}
    for j in ARM:
        lo, hi = limits[j]
        q[j] = float(np.clip(q_seed.get(j, 0.0), lo, hi))
    tol = 0.01 if mode == 'full' else 0.017

    def state(qv):
        t = fk_full(chain, qv)
        R = t[:3, :3]
        ep = p_des - t[:3, 3]
        if mode == 'full':
            eo = _rot_err(R, R_des)
        else:  # 'z': 指の伸び方向（TCP +z）だけを合わせ、軸まわりは自由にする
            eo = np.cross(R[:, 2], R_des[:, 2])
        return ep, eo, R

    w_score = 0.01 if mode == 'z' else 0.05

    def score(ep, eo):
        return float(np.linalg.norm(ep) + w_score * np.linalg.norm(eo))

    def step_dq(qv, ep, eo, R, w):
        _, frames = chain.fk(qv)
        Jp = chain.jacobian(qv)
        if w == 0.0:
            J, e = Jp, ep
        else:
            Jr = np.zeros((3, len(frames)))
            if mode == 'full':
                for i, (_, axis) in enumerate(frames):
                    Jr[:, i] = axis
                e_rot = eo
            else:
                z = R[:, 2]
                for i, (_, axis) in enumerate(frames):
                    Jr[:, i] = np.cross(np.cross(axis, z), R_des[:, 2])
                e_rot = -eo
            J = np.vstack([Jp, w * Jr])
            e = np.concatenate([ep, w * e_rot])
        lam = 0.05
        dq = J.T @ np.linalg.solve(J @ J.T + lam * lam * np.eye(J.shape[0]), e)
        mx = float(np.max(np.abs(dq))) if dq.size else 0.0
        if mx > 0.08:
            dq = dq * (0.08 / mx)
        return dq

    def stepped(qv, dq, scale):
        out = {}
        for i, j in enumerate(chain.joint_names):
            if j in qv:
                lo, hi = limits[j]
                out[j] = float(np.clip(qv[j] + scale * dq[i], lo, hi))
        return out

    ep, eo, R = state(q)
    best_q, best_score = dict(q), score(ep, eo)
    budget = iters
    # 段階A: 位置のみ（誤差が減るステップだけ受容する）。
    # 'z' は位置の収束条件まで、'full' は混合反復へ渡す 0.02 まで寄せる。
    pos_goal = 0.0015 if mode == 'z' else 0.02
    while budget > 0 and np.linalg.norm(ep) >= pos_goal:
        budget -= 1
        dq = step_dq(q, ep, eo, R, 0.0)
        accepted = False
        for scale in (1.0, 0.5, 0.25, 0.125):
            q_t = stepped(q, dq, scale)
            ep_t, eo_t, R_t = state(q_t)
            if np.linalg.norm(ep_t) < np.linalg.norm(ep) - 1e-12:
                q, ep, eo, R = q_t, ep_t, eo_t, R_t
                accepted = True
                break
        if not accepted:
            break
    if score(ep, eo) < best_score:
        best_q, best_score = dict(q), score(ep, eo)
    if mode == 'z':
        # 段階B（'z'）: 姿勢詰め（位置を悪化させるステップは採用しない）
        band = float(np.linalg.norm(ep)) + 0.0003

        def cost(ep_, eo_):
            return float(ep_ @ ep_ + 0.36 * float(eo_ @ eo_))

        cur = cost(ep, eo)
        while budget > 0:
            if np.linalg.norm(ep) < 0.0015 and np.linalg.norm(eo) < tol:
                best_q = dict(q)
                break
            budget -= 1
            dq = step_dq(q, ep, eo, R, 0.6)
            accepted = False
            for scale in (1.0, 0.5, 0.25, 0.125):
                q_t = stepped(q, dq, scale)
                ep_t, eo_t, R_t = state(q_t)
                if np.linalg.norm(ep_t) > max(band, np.linalg.norm(ep)):
                    continue
                if cost(ep_t, eo_t) < cur - 1e-12:
                    q, ep, eo, R, cur = q_t, ep_t, eo_t, R_t, cost(ep_t, eo_t)
                    accepted = True
                    break
            if not accepted:
                break
            if score(ep, eo) < best_score:
                best_q, best_score = dict(q), score(ep, eo)
    else:
        # 段階B'（'full'）: 位置と姿勢の混合反復。重みは現在点の |ep| で決め、
        # 受容判定もその重みで測る（重みが状態で変わることによる停滞を避ける）。
        while budget > 0:
            if np.linalg.norm(ep) < 0.0015 and np.linalg.norm(eo) < tol:
                best_q = dict(q)
                break
            budget -= 1
            w = _rot_weight(float(np.linalg.norm(ep)))

            def merit(ep_, eo_):
                return float(ep_ @ ep_ + w * w * float(eo_ @ eo_))

            cur = merit(ep, eo)
            dq = step_dq(q, ep, eo, R, w)
            accepted = False
            for scale in (1.0, 0.5, 0.25, 0.125):
                q_t = stepped(q, dq, scale)
                ep_t, eo_t, R_t = state(q_t)
                if merit(ep_t, eo_t) < cur - 1e-12:
                    q, ep, eo, R = q_t, ep_t, eo_t, R_t
                    accepted = True
                    break
            if not accepted:
                break
            if score(ep, eo) < best_score:
                best_q, best_score = dict(q), score(ep, eo)
    t = fk_full(chain, best_q)
    R = t[:3, :3]
    return (best_q, float(np.linalg.norm(p_des - t[:3, 3])),
            float(np.linalg.norm(_rot_err(R, R_des))))


def ik(chain, q_seed, p_des, R_des, mode='full'):
    """複数シードで解いて最良のものを返す。(q, 位置誤差, 全姿勢誤差)

    A1: シードを追加した。採点の姿勢の重みはモードで変える（'z' は位置主体で
    1 rad ≒ 10 mm、'full' は旧実装と同じ 1 rad ≒ 50 mm）。姿勢の量はモードが
    実際に制御するもの（'z' では z 軸方向の誤差）で測る。戻り値の全姿勢誤差の
    定義は不変。
    """
    seeds = [q_seed,
             {**q_seed, 'wrist_flex': 0.6},
             {j: 0.0 for j in ARM},
             {**q_seed, 'elbow_flex': 0.8, 'wrist_flex': 0.6},
             {**q_seed, 'shoulder_lift': -1.2, 'elbow_flex': 1.6, 'wrist_flex': 0.8},
             {**q_seed, 'shoulder_pan': q_seed.get('shoulder_pan', 0.0) + 0.6,
              'elbow_flex': 1.0, 'wrist_flex': 0.6},
             {'shoulder_pan': 0.0, 'shoulder_lift': -0.6, 'elbow_flex': 1.0,
              'wrist_flex': 0.4, 'wrist_roll': 0.0},
             {**q_seed, 'shoulder_pan': q_seed.get('shoulder_pan', 0.0) - 0.6,
              'elbow_flex': 1.0, 'wrist_flex': 0.6},
             {**q_seed, 'elbow_flex': -1.0, 'wrist_flex': 0.8}]
    best = None
    for s in seeds:
        q, pe, fe = _ik_single(chain, s, p_des, R_des, mode)
        if mode == 'z':
            t = fk_full(chain, q)
            oe = float(np.linalg.norm(np.cross(t[:3, :3][:, 2], R_des[:, 2])))
        else:
            oe = fe
        score = pe + oe * (0.01 if mode == 'z' else 0.05)
        if best is None or score < best[0]:
            best = (score, q, pe, fe)
    return best[1], best[2], best[3]



CSV_PATH = os.environ.get('WD_CSV', '/eval/wheelduck-cycle/timeseries.csv')
C_U2R = np.array([[0.0, 0.0, 1.0], [-1.0, 0.0, 0.0], [0.0, 1.0, 0.0]])  # v_ros = C @ v_unity


def quat_to_mat(x, y, z, w):
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def read_latest_measurement(min_t=None, timeout_s=15.0):
    """試行ランナーの時系列 CSV の最終行から TCP・対象物の実測（ROS 世界）を読む。
    コンテナ越しのファイル共有で古い内容が見えることがあるため、min_t より古い行は
    待ち直して読み直す。"""
    deadline = time.time() + timeout_s
    while True:
        with open(CSV_PATH) as f:
            lines = f.read().strip().split('\n')
        v = None
        for line in reversed(lines):  # 書き込み途中の最終行は読み飛ばす
            try:
                cand = [float(x) for x in line.split(',')]
                if len(cand) == 18:
                    v = cand
                    break
            except ValueError:
                continue
        if v is None:
            if time.time() > deadline:
                raise RuntimeError('no complete csv row')
            time.sleep(0.5)
            continue
        if min_t is None or v[0] >= min_t or time.time() > deadline:
            break
        time.sleep(0.5)
    tcp_u = np.array(v[1:4]); obj_u = np.array(v[4:7])
    R_u = quat_to_mat(v[10], v[11], v[12], v[13])
    R_ros = C_U2R @ R_u @ C_U2R.T
    return {'t': v[0], 'tcp': C_U2R @ tcp_u, 'obj': C_U2R @ obj_u, 'R': R_ros,
            'grip': v[7], 'attached': int(v[9])}



EVENTS_PATH = os.environ.get('WD_EVENTS', '/eval/wheelduck-cycle/events.jsonl')


def read_attach_event(timeout_s=8.0):
    """ランナーの events.jsonl から attach イベント（obj_in_tcp は Unity の TCP 系）を待つ。"""
    deadline = time.time() + timeout_s
    while time.time() < deadline:
        try:
            with open(EVENTS_PATH) as f:
                for line in f:
                    if '"attach"' in line:
                        d = json.loads(line)
                        detail = d.get('detail', '')
                        for part in detail.split(' '):
                            if part.startswith('obj_in_tcp='):
                                tup = part.split('=', 1)[1].strip('()').split(',')
                                u = np.array([float(x) for x in tup])
                                # Unity の TCP 系 → ROS の TCP 系: v_ros = (z_u, -x_u, y_u)
                                return {'t': d.get('t'), 'obj_in_tcp_ros': np.array([u[2], -u[0], u[1]]),
                                        'detail': detail}
        except Exception:
            pass
        time.sleep(0.4)
    return None


def release_gate_decision(obj_center, target_center):
    """解放前の到達確認（B2）の判定（純粋関数）。

    到達誤差ノルム（実測の対象物中心と配置目標の3次元距離）を閾値
    RELEASE_GATE_THRESHOLD_M（0.05 m、事前登録で確定）と照合する。
    判定は位置のみで、静定成否はここでは見ない。obj_center が None
    （実測が得られなかった）の場合は不成立として扱う（fail-closed）。
    戻り値は記録用の dict。
    """
    rec = {'threshold_m': RELEASE_GATE_THRESHOLD_M,
           'obj_center_ros': (None if obj_center is None
                              else [float(v) for v in obj_center]),
           'target_center_ros': [float(v) for v in target_center],
           'err_norm_m': None,
           'passed': False}
    if obj_center is not None:
        err = float(np.linalg.norm(np.asarray(obj_center, dtype=float)
                                   - np.asarray(target_center, dtype=float)))
        rec['err_norm_m'] = err
        rec['passed'] = bool(err <= RELEASE_GATE_THRESHOLD_M)
    return rec


def record_release_gate(node, obj_center, target_center, place_leg_name):
    """到達確認の判定に、照合用の配置 leg の静定記録を添えて返す（B2）。

    静定成否は成立の条件には含めない（事前登録の確定事項）。判定結果は
    呼び出し側が結果記録（本体経路は release_gate、継続経路は
    continuation.release_gate）へ残す。
    """
    rec = release_gate_decision(obj_center, target_center)
    leg_rec = next((l for l in reversed(node.results['legs'])
                    if l['leg'] == place_leg_name), {})
    rec['place_leg'] = place_leg_name
    rec['place_settled'] = leg_rec.get('settled')
    rec['place_final_joint_err_rad'] = leg_rec.get('final_joint_err_rad')
    err_s = 'None' if rec['err_norm_m'] is None else f"{rec['err_norm_m'] * 1000:.1f}mm"
    print(f"[wd_pick] release_gate: err_norm={err_s} "
          f"threshold={RELEASE_GATE_THRESHOLD_M * 1000:.0f}mm "
          f"passed={rec['passed']} place_settled={rec['place_settled']}", flush=True)
    return rec


def refine_place_target(node, release_center, place_base, place_approach_base, **leg_kw):
    """配置側の実測補正（A3）。

    place_approach の高さ（配置点の 70 mm 上）で、実測の対象物位置と
    TCP 姿勢から保持関係を再推定し、配置目標を組み直す。到達側の誤差
    （成分C）は、関節静定誤差による実 TCP 位置のずれと、移動中の TCP
    姿勢変化で保持オフセットの世界表現が回転する分からなり、並進 delta
    の一回補正（試行11の継続の方式）では回転分を吸収できない。ここでは
    掴み側センタリングと同じ形で、次の補正を最大3回まで反復する。

      1. 保持関係の再推定（1回目の補正）: held_tcp = R_meas^T
         (obj_meas - tcp_meas)。TCP 本体系のオフセットとして測り直す
         ため、接続イベント時点の値が持ち上げ・運搬の間にずれた分も
         取り込む。再推定値から A2 の公称姿勢で配置目標を組み直す。
      2. 並進フィードバック（2回目以降の補正）: アプローチ高さでの
         対象物位置の実測誤差（目標は release_center の 70 mm 上）を
         配置目標へ加える。組み直しと実測誤差の加算を同じ回に重ねると
         保持関係のずれ分を二重に数えて振動するため、回ごとに分ける
         （オフラインの腕モデルで確認済み）。
      3. 姿勢の扱い: 保持関係の再推定は実測姿勢の系で行う（姿勢込み）。
         一方、指令姿勢は A2 の公称のままにする。配置姿勢では IK が
         公称姿勢を小さい誤差で実現できる（run4 の配置 leg で姿勢誤差
         1.70 度）一方、アプローチ姿勢の実測姿勢誤差は IK の到達限界に
         由来し（同じ leg で 15.86 度）、それを打ち消す指令姿勢を出すと
         配置 leg の IK 位置・姿勢誤差が悪化した（run5 attempt1 の
         実測: 補正を重ねるごとに IK 姿勢誤差が 31.68 度→59.04 度へ
         拡大し、配置目標との差は 24.9 mm で run4 の 9.0 mm より悪化）。
         そのため指令姿勢の事前回転は採らない。

    終了条件と打ち切りは掴み側センタリングと同じ（誤差 3 mm 未満で
    終了、50 mm 超は補正を打ち切る）。leg の許容値・静定判定は
    変更しない（leg_kw は継続経路の呼び出し側が渡す分のみ）。

    戻り値: (place_base, place_approach_base, R_place_base, 記録リスト)
    """
    R_place_base = R_TCP_BASE
    records = []
    for it in range(3):
        m = read_latest_measurement(min_t=node.clock_sec - 2.5)
        held_tcp = m['R'].T @ (m['obj'] - m['tcp'])
        obj_des_approach = release_center + np.array([0.0, 0.0, 0.07])
        err_w = obj_des_approach - m['obj']
        records.append({'iter': it,
                        'obj_err_world': [float(v) for v in err_w],
                        'held_tcp_meas': [float(v) for v in held_tcp],
                        'tcp_world': [float(v) for v in m['tcp']],
                        'obj_world': [float(v) for v in m['obj']]})
        print(f'[wd_pick] place_centering {it}: obj_err={np.round(err_w, 4)} '
              f'held_tcp={np.round(held_tcp, 4)}', flush=True)
        if np.linalg.norm(err_w) < 0.003:
            break
        if np.linalg.norm(err_w) > 0.05:
            print('[wd_pick] place_centering: err too large, skip correction', flush=True)
            records.append({'iter': it, 'skipped': 'err_too_large'})
            break
        if it == 0:
            # 1. 再推定した保持関係から配置目標を組み直す（A2 の公称姿勢で変換）
            place_tcp_world = release_center - R_TCP_WORLD @ held_tcp
            place_base = world_to_base(place_tcp_world)
        else:
            # 2. アプローチ高さでの実測誤差を並進フィードバックする
            d_base = np.array([err_w[1], -err_w[0], err_w[2]])  # 世界デルタを base 系へ（yaw -90deg）
            place_base = place_base + d_base
        place_approach_base = place_base + np.array([0.0, 0.0, 0.07])
        # 指令姿勢は A2 の公称のまま（R_place_base は R_TCP_BASE から変えない。
        # 理由は docstring の「姿勢の扱い」参照）
        if not node.leg(f'place_center_{it}', place_approach_base, GRIP_CLOSE,
                        R_base=R_place_base, speed=0.3, **leg_kw):
            records.append({'iter': it, 'leg_failed': True})
            break
        node.hold(GRIP_CLOSE, 0.6)
    return place_base, place_approach_base, R_place_base, records


def refine_place_at_height(node, release_center, place_base, **leg_kw):
    """配置側の実測補正（A3、配置高さでの第2段）。

    アプローチ高さの補正（refine_place_target）でアプローチ時点の誤差は
    詰まるが、降下の間に TCP 姿勢が変わり、保持オフセットの世界表現が
    回転して到達誤差が残る（run5 attempt1/2 の実測: アプローチ高さで
    28 mm 級→6 mm 級まで収束しても、解放直前の配置目標との差は
    24.8〜24.9 mm で、方向は両試行とも -x/+z で一致）。そこで配置高さ
    まで降りた後に、解放直前の対象物位置を実測して同じ高さのまま
    フィードバック補正を最大2回かける。同じ高さでの小さい移動では
    TCP 姿勢はほぼ変わらないため、掴み側センタリングと同じく実測
    誤差をそのまま詰められる。終了条件と打ち切りは第1段と同じ
    （3 mm 未満で終了、50 mm 超は打ち切り、未接続なら中断）。

    戻り値: (place_base, 記録リスト)
    """
    records = []
    for it in range(2):
        m = read_latest_measurement(min_t=node.clock_sec - 2.5)
        if not m['attached']:
            records.append({'iter': it, 'skipped': 'not_attached'})
            print('[wd_pick] place_height_centering: not attached, skip', flush=True)
            break
        err_w = release_center - m['obj']
        records.append({'iter': it,
                        'obj_err_world': [float(v) for v in err_w],
                        'tcp_world': [float(v) for v in m['tcp']],
                        'obj_world': [float(v) for v in m['obj']]})
        print(f'[wd_pick] place_height_centering {it}: obj_err={np.round(err_w, 4)}', flush=True)
        if np.linalg.norm(err_w) < 0.003:
            break
        if np.linalg.norm(err_w) > 0.05:
            print('[wd_pick] place_height_centering: err too large, skip correction', flush=True)
            records.append({'iter': it, 'skipped': 'err_too_large'})
            break
        d_base = np.array([err_w[1], -err_w[0], err_w[2]])  # 世界デルタを base 系へ（yaw -90deg）
        place_base = place_base + d_base
        if not node.leg(f'place_correct_{it}', place_base, GRIP_CLOSE,
                        speed=0.25, **leg_kw):
            records.append({'iter': it, 'leg_failed': True})
            break
        node.hold(GRIP_CLOSE, 0.6)
    return place_base, records


class PickDriver(Node):
    def __init__(self, chain):
        super().__init__('wd_pick')
        self.chain = chain
        self.states = {}
        self.clock_sec = None
        self.create_subscription(JointState, '/joint_states', self._on_states, 10)
        self.create_subscription(Clock, '/clock', self._on_clock, 10)
        self.pub = self.create_publisher(JointState, '/joint_commands', 10)
        self.phases = []
        self.results = {'legs': []}
        self.release_detail = {}

    def _on_states(self, msg):
        for n, p in zip(msg.name, msg.position):
            self.states[n] = float(p)

    def _on_clock(self, msg):
        self.clock_sec = msg.clock.sec + msg.clock.nanosec * 1e-9

    def spin_for(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    def wait_ready(self, timeout=180.0):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.2)
            if len(self.states) >= 6 and self.clock_sec is not None:
                return True
        return False

    def phase(self, name):
        self.phases.append({'phase': name, 'clock': self.clock_sec})
        print(f'[wd_pick] phase {name} at clock {self.clock_sec}', flush=True)

    def current_q(self):
        return {j: self.states.get(j, 0.0) for j in JOINTS}

    def move_to(self, q_target, gripper, duration_min=0.0, timeout=30.0, speed=0.55, settle_err=0.012):
        """関節空間を直線補間しながら指令を流し、落ち着くまで待つ。"""
        q_start = self.current_q()
        dist = max(abs(q_target[j] - q_start[j]) for j in ARM)
        duration = max(duration_min, dist / speed)
        t0 = time.monotonic()
        settled_since = None
        while True:
            now = time.monotonic()
            frac = min(1.0, (now - t0) / max(duration, 0.01))
            msg = JointState()
            msg.name = JOINTS
            msg.position = [
                q_start[j] + (q_target[j] - q_start[j]) * frac if j in ARM
                else (q_start[j] + (gripper - q_start[j]) * frac)
                for j in JOINTS]
            self.pub.publish(msg)
            rclpy.spin_once(self, timeout_sec=0.02)
            if frac >= 1.0:
                err = max(abs(self.states.get(j, 0.0) - q_target[j]) for j in ARM)
                if err < settle_err:
                    if settled_since is None:
                        settled_since = now
                    elif now - settled_since > 0.4:
                        return True, err
                else:
                    settled_since = None
            if now - t0 > timeout:
                err = max(abs(self.states.get(j, 0.0) - q_target[j]) for j in ARM)
                return False, err

    def close_with_hold(self, grasp_base, R_base, timeout=16.0):
        """閉じながら TCP 位置を実測フィードバックで保持する。
        深い姿勢では接触反力でアームが退き、顎が対象物で止まらないため、
        CSV の実測 TCP が掴み位置からずれたら IK で目標を寄せ直す。"""
        m0 = read_latest_measurement(min_t=self.clock_sec - 2.5)
        tcp_hold = m0['tcp']
        q_cmd = self.current_q()
        target_base = grasp_base.copy()
        grip_from = self.states.get('gripper', GRIP_OPEN)
        t0 = time.monotonic()
        last_corr = t0
        while time.monotonic() - t0 < timeout:
            now = time.monotonic()
            frac = min(1.0, (now - t0) / 2.5)
            grip = grip_from + (GRIP_CLOSE - grip_from) * frac
            if now - last_corr > 0.4:
                last_corr = now
                try:
                    m = read_latest_measurement(min_t=self.clock_sec - 2.5, timeout_s=2.0)
                    err_w = tcp_hold - m['tcp']
                    if np.linalg.norm(err_w) > 0.002:
                        target_base = target_base + np.array([err_w[1], -err_w[0], err_w[2]])
                        q_sol, pe, _ = ik(self.chain, q_cmd, target_base, R_base, mode='full')
                        if pe < 0.01:
                            q_cmd = q_sol
                except Exception:
                    pass
            msg = JointState()
            msg.name = JOINTS
            msg.position = [q_cmd[j] if j in ARM else grip for j in JOINTS]
            self.pub.publish(msg)
            rclpy.spin_once(self, timeout_sec=0.02)
        err = max(abs(self.states.get(j, 0.0) - q_cmd[j]) for j in ARM)
        return self.states.get('gripper', 1.0) < 0.45, err

    def hold(self, gripper, seconds):
        q = self.current_q()
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            msg = JointState()
            msg.name = JOINTS
            msg.position = [q[j] if j != 'gripper' else gripper for j in JOINTS]
            self.pub.publish(msg)
            rclpy.spin_once(self, timeout_sec=0.02)

    def open_in_place(self, duration=1.5, descent=RELEASE_DESCENT):
        """配置高さで開く。開動作と同期した下降補償つき（B1＋G対処）。

        開きながらの上昇はしない（B1）。開動作中の対象物の持ち上がり
        （成分G）への対処として、開動作と同じ進捗率で
        アームを最大 descent だけ真下へ下げる。下降先の姿勢は、現在
        姿勢の TCP を真下へ descent ずらした IK 解（姿勢は現在姿勢の
        FK を保持する）で、leg の許容値（0.016 m）以内で解けない
        場合は補償なし（従来どおり現在姿勢を保持する開き方）へ倒す。
        適用した補償の内訳は self.release_detail に残し、呼び出し側が
        解放の記録へ含める。
        戻り値は (手順が完了したか, 最終指令姿勢に対する関節誤差の
        最終値)。補償なしの場合は最終指令姿勢＝保持姿勢で、従来の
        保持関節誤差と同じ定義になる。
        """
        q_hold = self.current_q()
        grip_from = q_hold['gripper']
        q_low = q_hold
        applied = False
        perr = None
        if descent > 0.0:
            try:
                fk = fk_full(self.chain, q_hold)
                p_low = fk[:3, 3] + np.array([0.0, 0.0, -descent])
                q_sol, perr, _rerr = ik(self.chain, q_hold, p_low,
                                        fk[:3, :3], mode='full')
                if perr <= 0.016:
                    q_low = q_sol
                    applied = True
            except Exception:
                perr = None
        self.release_detail = {'descent_target_m': descent,
                               'descent_applied': applied,
                               'descent_ik_pos_err_m': perr}
        t0 = time.monotonic()
        while time.monotonic() - t0 < duration:
            frac = min(1.0, (time.monotonic() - t0) / max(duration, 0.01))
            grip = grip_from + (GRIP_RELEASE - grip_from) * frac
            msg = JointState()
            msg.name = JOINTS
            msg.position = [
                (q_hold[j] + (q_low[j] - q_hold[j]) * frac) if j != 'gripper'
                else grip for j in JOINTS]
            self.pub.publish(msg)
            rclpy.spin_once(self, timeout_sec=0.02)
        err = max(abs(self.states.get(j, 0.0) - q_low[j]) for j in ARM)
        return True, err

    def leg(self, name, p_base, gripper, mode='full', tol=0.016, R_base=None, **kw):
        q_now = self.current_q()
        q_sol, perr, rerr = ik(self.chain, q_now, p_base, R_base if R_base is not None else R_TCP_BASE, mode=mode)
        print(f'[wd_pick] leg {name}: ik pos_err={perr*1000:.1f}mm rot_err={math.degrees(rerr):.2f}deg '
              f'target_base={np.round(p_base, 4)}', flush=True)
        self.results['legs'].append({'leg': name, 'mode': mode, 'ik_pos_err_m': perr,
                                     'ik_rot_err_rad': rerr, 'ik_tol_m': tol,
                                     'settle_err_rad': kw.get('settle_err', 0.012),
                                     'target_base': [float(v) for v in p_base]})
        if perr > tol:
            return False
        ok, err = self.move_to(q_sol, gripper, **kw)
        self.results['legs'][-1].update({'settled': ok, 'final_joint_err_rad': err})
        print(f'[wd_pick] leg {name}: settled={ok} final_err={err:.4f}', flush=True)
        return ok

    def note_interruption(self, leg_name):
        """中断の記録（C2）。

        中断点の leg 名、理由（IK 位置誤差が leg の許容値を超えたか、
        静定判定に未達だったか）、IK 位置誤差、最終関節誤差、その leg の
        許容値と静定の閾値、中断時点の実測（TCP・対象物位置・接続の
        有無）を results['interruption'] に残す。判定値そのものは
        変更しない。
        """
        leg_rec = next((l for l in reversed(self.results['legs'])
                        if l['leg'] == leg_name), {})
        reason = 'not_settled' if 'settled' in leg_rec else 'ik_tolerance'
        rec = {'leg': leg_name, 'reason': reason,
               'ik_pos_err_m': leg_rec.get('ik_pos_err_m'),
               'ik_tol_m': leg_rec.get('ik_tol_m'),
               'final_joint_err_rad': leg_rec.get('final_joint_err_rad'),
               'settle_err_rad': leg_rec.get('settle_err_rad'),
               'clock': self.clock_sec}
        try:
            m = read_latest_measurement(min_t=self.clock_sec - 2.5, timeout_s=2.0)
            rec['meas'] = {'tcp': [float(v) for v in m['tcp']],
                           'obj': [float(v) for v in m['obj']],
                           'attached': m['attached']}
        except Exception as e:
            rec['meas'] = {'error': str(e)}
        self.results['interruption'] = rec
        print(f'[wd_pick] interruption at leg {leg_name}: reason={reason} '
              f'ik_pos_err={rec["ik_pos_err_m"]} '
              f'final_joint_err={rec["final_joint_err_rad"]}', flush=True)
        return rec


def run_continuation(node):
    """中断時の継続手順（C1）。

    接続済み・保持中の状態から、実測補正で運搬→配置→解放→退避を
    完了させる定型フロー。試行11・12の継続（wd_place_fix.py、
    wd_carry_fix.py）と run3〜run5 の継続（wd_carry_a2b1.py、
    wd_carry_a1.py、wd_carry_a3.py）で確立した形をドライバへ
    取り込んだもので、手順と記録の形はそれらと揃える。

      - 配置目標は接続イベントの実測の保持関係から公称姿勢で
        組み直す（A2）
      - 配置側の実測補正（A3）を継続側でも同じく使う
      - 配置 leg の静定は継続で確立した 0.03 rad（CONT_SETTLE_ERR）を
        使う。本体ドライバの静定判定（0.012 rad）は変更しない
      - 解放は配置高さで開く（B1＋開動作と同期した下降補償による
        G対処）。上昇は退避側の leg で行う

    経過と結果は results['continuation'] に残す（継続側の leg 記録は
    本体と同じ legs に積む）。戻り値は results['continuation'] の dict。
    """
    cont = {'from_leg': node.results['interruption']['leg'],
            'place_leg_settle_err_rad': CONT_SETTLE_ERR,
            'completed': False}
    node.results['continuation'] = cont
    att = read_attach_event(timeout_s=2.0)
    cont['attach_event'] = att['detail'] if att else None
    print(f"[carry] attach: {cont['attach_event']}", flush=True)
    m = read_latest_measurement(min_t=node.clock_sec - 2.5)
    cont['before'] = {'tcp': [float(v) for v in m['tcp']],
                      'obj': [float(v) for v in m['obj']],
                      'attached': m['attached']}
    print(f"[carry] before tcp={np.round(m['tcp'], 4)} obj={np.round(m['obj'], 4)} "
          f"att={m['attached']}", flush=True)

    release_center = TRAY_CENTER_WORLD + np.array([0.0, 0.0, 0.020 + RELEASE_DROP])
    place_base = world_to_base(release_center - R_TCP_WORLD @ HELD_OFFSET)
    if att is not None:
        held_tcp = att['obj_in_tcp_ros']
        held_world = R_TCP_WORLD @ held_tcp  # A2: 公称姿勢で変換
        place_base = world_to_base(release_center - held_world)
        cont['place_corrected'] = {'method': 'nominal_pose',
                                   'held_world': [float(v) for v in held_world],
                                   'place_base': [float(v) for v in place_base]}
        print(f'[carry] corrected place_base={np.round(place_base, 4)}', flush=True)
    place_approach_base = place_base + np.array([0.0, 0.0, 0.07])

    ok1 = node.leg('place_approach', place_approach_base, GRIP_CLOSE,
                   tol=0.025, speed=0.4, settle_err=CONT_SETTLE_ERR,
                   timeout=CONT_TIMEOUT)
    # A3: 配置側の実測補正（反復＋姿勢込み）。継続側でも本体と同じ補正を使う。
    place_base, place_approach_base, R_place_base, pc_records = refine_place_target(
        node, release_center, place_base, place_approach_base,
        settle_err=CONT_SETTLE_ERR, timeout=CONT_TIMEOUT)
    cont['place_centering'] = pc_records
    cont['place_target_final'] = {
        'place_base': [float(v) for v in place_base],
        'R_place_base': [[float(v) for v in row] for row in R_place_base]}
    ok2 = node.leg('place', place_base, GRIP_CLOSE,
                   speed=0.25, settle_err=CONT_SETTLE_ERR, timeout=CONT_TIMEOUT,
                   R_base=R_place_base)
    node.hold(GRIP_CLOSE, 0.8)
    # A3 第2段: 配置高さでの実測補正（降下中の姿勢変化による到達誤差を詰める）。
    place_base, ph_records = refine_place_at_height(
        node, release_center, place_base, settle_err=CONT_SETTLE_ERR,
        timeout=CONT_TIMEOUT)
    cont['place_height_centering'] = ph_records
    cont['legs_ok'] = {'place_approach': bool(ok1), 'place': bool(ok2)}
    node.hold(GRIP_CLOSE, 0.8)
    try:
        m2 = read_latest_measurement(min_t=node.clock_sec - 2.5)
        at_release_obj = m2['obj']
        cont['at_release'] = {'tcp': [float(v) for v in m2['tcp']],
                              'obj': [float(v) for v in m2['obj']],
                              'attached': m2['attached']}
        print(f"[carry] at_release obj={np.round(m2['obj'], 4)}", flush=True)
    except Exception as e:
        # 実測が得られない場合はゲート不成立として扱う（fail-closed、
        # 事前登録 §6。本体経路と同じ扱い）。at_release には得られな
        # かった旨を残す。
        at_release_obj = None
        cont['at_release'] = {'error': str(e)}
        print(f'[carry] at_release measurement failed: {e}', flush=True)

    # B2: 解放前の到達確認。継続経路でも解放の直前に必ず
    # ゲートを通す。判定は位置のみ（静定成否は条件に含めない）。
    gate = record_release_gate(node, at_release_obj, release_center, 'place')
    cont['release_gate'] = gate
    if not gate['passed']:
        # 不成立: 解放へ進まず、保持したまま停止する（サイクル未完了）。
        cont['stopped_by_release_gate'] = True
        node.hold(GRIP_CLOSE, 1.0)
        print('[carry] release gate not passed; holding and stopping', flush=True)
        return cont

    # B1＋G対処: 配置高さで開く（下降補償は open_in_place 側）。
    # 上昇は退避側の leg で行う。
    ok, err = node.open_in_place(duration=1.5)
    cont['release'] = {'mode': 'in_place_descent', 'settled': ok,
                       'joint_err': err,
                       'gripper_state': node.states.get('gripper'),
                       **node.release_detail}
    print(f'[carry] release (in place) joint_err={err:.4f}', flush=True)
    node.hold(GRIP_RELEASE, 2.0)
    node.leg('retreat_lift', place_approach_base, GRIP_RELEASE, mode='z',
             tol=0.03, speed=0.4)
    node.leg('retreat_ready', np.array([0.22, 0.0, 0.16]), GRIP_RELEASE,
             mode='z', tol=0.03, speed=0.4)
    node.hold(GRIP_RELEASE, 1.0)
    m3 = read_latest_measurement(min_t=node.clock_sec - 2.5)
    cont['final'] = {'tcp': [float(v) for v in m3['tcp']],
                     'obj': [float(v) for v in m3['obj']],
                     'attached': m3['attached']}
    print(f"[carry] final obj={np.round(m3['obj'], 4)} att={m3['attached']}", flush=True)
    cont['completed'] = True
    return cont


def main():
    os.makedirs(OUT_DIR, exist_ok=True)
    urdf = os.path.join(REPO_ROOT, 'ros2_ws', 'src', 'so101_description',
                        'urdf', 'so101_new_calib.urdf')
    chain = load_chain(urdf)
    rclpy.init()
    node = PickDriver(chain)
    code = 0
    try:
        if not node.wait_ready():
            node.results['error'] = 'wait_ready timeout'
            code = 1
            raise SystemExit
        node.phase('start')
        q0 = node.current_q()
        fk0 = fk_full(chain, q0)
        print(f'[wd_pick] start joints={ {k: round(v, 3) for k, v in q0.items()} }', flush=True)
        print(f'[wd_pick] fk tcp_base={np.round(fk0[:3, 3], 4)}', flush=True)
        node.results['start_joints'] = q0

        obj_base = world_to_base(OBJ_WORLD)
        grasp_tcp_world = OBJ_WORLD - R_TCP_WORLD @ MOUTH_APPROACH
        grasp_base = world_to_base(grasp_tcp_world)
        approach_base = grasp_base + np.array([0.0, 0.0, 0.09])
        ready_base = np.array([0.22, 0.0, 0.16])

        node.phase('to_ready')
        if not node.leg('ready', ready_base, GRIP_OPEN, mode='z', tol=0.03):
            node.note_interruption('ready')
            raise SystemExit
        node.phase('approach')
        if not node.leg('approach', approach_base, GRIP_OPEN):
            node.note_interruption('approach')
            raise SystemExit
        node.phase('descend_half')
        half_base = grasp_base + np.array([0.0, 0.0, 0.03])
        if not node.leg('descend_half', half_base, GRIP_OPEN, speed=0.2):
            node.note_interruption('descend_half')
            raise SystemExit
        node.hold(GRIP_OPEN, 1.0)
        # 実測センタリング：モデルの FK と Unity 側の TCP には姿勢依存の差があるため、
        # ハーフ降下位置で CSV の実測から口の中心と対象物中心のずれを測り、目標を補正する。
        node.phase('centering')
        R_grasp_base = R_TCP_BASE
        for it in range(3):
            m = read_latest_measurement(min_t=node.clock_sec - 2.5)
            mouth = m['tcp'] + m['R'] @ MOUTH_APPROACH
            # ハーフ降下位置では口の中心は対象物中心の 30mm 上にあるのが設計どおり。
            err_w = (m['obj'] + np.array([0.0, 0.0, 0.03])) - mouth
            print(f'[wd_pick] centering {it}: mouth_err={np.round(err_w, 4)}', flush=True)
            node.results.setdefault('centering', []).append(
                {'iter': it, 'mouth_err_world': [float(v) for v in err_w]})
            if np.linalg.norm(err_w) < 0.003:
                break
            if np.linalg.norm(err_w) > 0.05:
                print('[wd_pick] centering: err too large, skip correction', flush=True)
                node.results.setdefault('centering', []).append({'iter': it, 'skipped': 'err_too_large'})
                break
            d_base = np.array([err_w[1], -err_w[0], err_w[2]])  # 世界デルタを base 系へ（yaw -90deg）
            grasp_base = grasp_base + d_base
            half_base = half_base + d_base
            E = m['R'] @ R_TCP_WORLD.T  # 世界系での姿勢誤差の推定
            R_corr_world = E.T @ R_TCP_WORLD
            R_grasp_base = np.array([[0.0, 1.0, 0.0], [-1.0, 0.0, 0.0], [0.0, 0.0, 1.0]]) @ R_corr_world  # Rz(-90deg) で base 系へ
            if not node.leg(f'center_{it}', half_base, GRIP_OPEN, R_base=R_grasp_base, speed=0.3):
                break
            node.hold(GRIP_OPEN, 0.6)
        node.phase('descend')
        if not node.leg('grasp', grasp_base, GRIP_OPEN, tol=0.006, speed=0.15, settle_err=0.05,
                        R_base=R_grasp_base):
            node.note_interruption('grasp')
            raise SystemExit
        node.phase('close')
        # 1段で閉じ切る（W4 の B1 手順と同じ形）。接続は Unity 側が「閉じた時点で
        # TCP から 0.03 m 以内」の読みで発動する。
        ok, err = node.move_to(node.current_q(), GRIP_CLOSE, duration_min=2.0, timeout=12.0, speed=0.3)
        node.results['close'] = {'settled': ok, 'joint_err': err,
                                 'gripper_state': node.states.get('gripper')}
        node.hold(GRIP_CLOSE, 3.0)
        try:
            m = read_latest_measurement()
            node.results['after_close_meas'] = {'tcp_obj_dist': float(np.linalg.norm(m['tcp'] - m['obj'])),
                                                'attached_flag': m['attached']}
        except Exception as e:
            node.results['after_close_meas'] = {'error': str(e)}
        node.results['after_close'] = dict(node.states)

        lift_base = grasp_base + np.array([0.0, 0.0, 0.08])
        node.phase('lift')
        # C1／C2: 保持・運搬中の leg（lift／place_approach／
        # place）が失敗したら、中断を記録したうえで保持したままドライバ内の
        # 定型フローで継続する（末尾の継続ブロック）。本体の静定判定
        # （0.012 rad）は変更していない。
        failed_leg = None
        if not node.leg('lift', lift_base, GRIP_CLOSE, speed=0.3):
            failed_leg = 'lift'

        if failed_leg is None:
            node.hold(GRIP_CLOSE, 1.0)

            release_center = TRAY_CENTER_WORLD + np.array([0.0, 0.0, 0.020 + RELEASE_DROP])
            place_tcp_world = release_center - R_TCP_WORLD @ HELD_OFFSET
            place_base = world_to_base(place_tcp_world)
            place_approach_base = place_base + np.array([0.0, 0.0, 0.07])
            # 接続時の保持関係（TCP に対する対象物の相対位置）を実測し、配置目標を組み直す。
            # A2: 配置姿勢は公称姿勢に固定する。保持オフセットの世界変換も公称姿勢
            # （R_TCP_WORLD）で行い、mode='z' の IK 解の FK 姿勢（軸まわり不定）への
            # 依存を排除する。配置の leg も公称姿勢の full 指定で解く。
            att = read_attach_event()
            node.results['attach_event'] = att['detail'] if att else None
            if att is not None:
                held_tcp = att['obj_in_tcp_ros']
                held_world = R_TCP_WORLD @ held_tcp
                place_tcp_world2 = release_center - held_world
                place_base = world_to_base(place_tcp_world2)
                place_approach_base = place_base + np.array([0.0, 0.0, 0.07])
                print(f'[wd_pick] place target corrected: held_world={np.round(held_world, 4)} '
                      f'place_base={np.round(place_base, 4)}', flush=True)
                node.results['place_corrected'] = {'method': 'nominal_pose',
                                                   'held_world': [float(v) for v in held_world],
                                                   'place_base': [float(v) for v in place_base]}
            node.phase('carry')
            if not node.leg('place_approach', place_approach_base, GRIP_CLOSE, tol=0.025, speed=0.4):
                failed_leg = 'place_approach'
        if failed_leg is None:
            node.phase('place_centering')
            # A3: 配置側の実測補正（反復化と姿勢込み補正）。保持関係を実測
            # 姿勢の系で再推定して配置目標を組み直し、以降は対象物位置の
            # 実測誤差の並進フィードバックを反復する（refine_place_target）。
            place_base, place_approach_base, R_place_base, pc_records = refine_place_target(
                node, release_center, place_base, place_approach_base)
            node.results['place_centering'] = pc_records
            node.results['place_target_final'] = {
                'place_base': [float(v) for v in place_base],
                'R_place_base': [[float(v) for v in row] for row in R_place_base]}
            node.phase('place')
            if not node.leg('place', place_base, GRIP_CLOSE, speed=0.25, R_base=R_place_base):
                failed_leg = 'place'
        if failed_leg is None:
            node.hold(GRIP_CLOSE, 0.8)
            node.phase('place_height_centering')
            # A3 第2段: 配置高さで解放直前の実測誤差を詰める（降下中の姿勢
            # 変化で生じる到達誤差への補正）。
            place_base, ph_records = refine_place_at_height(node, release_center, place_base)
            node.results['place_height_centering'] = ph_records
            node.hold(GRIP_CLOSE, 0.8)
            node.phase('release_gate')
            # B2: 解放前の到達確認。解放動作開始直前の実測
            # （成分G の読みのために残す at_release と同じ実測）で到達
            # 誤差ノルムを閾値と照合し、位置のみで解放の可否を決める。
            try:
                m_rel = read_latest_measurement(min_t=node.clock_sec - 2.5)
                at_release_obj = [float(v) for v in m_rel['obj']]
            except Exception:
                at_release_obj = None
            gate = record_release_gate(node, at_release_obj, release_center, 'place')
            node.results['release_gate'] = gate
            if not gate['passed']:
                # 不成立: 解放へ進まず、保持したまま停止する。その
                # attempt はサイクル未完了として記録する。
                node.results['cycle_completed'] = False
                node.hold(GRIP_CLOSE, 1.0)
                node.phase('done')
                node.results['final_joints'] = dict(node.states)
            else:
                node.phase('release')
                # B1: 解放手順の分離。配置高さでグリッパを開き、解放を配置
                # 高さで済ませる。上昇は退避側の leg で行う。
                # G対処: 開動作と同期した下降補償つきで開く。
                ok, err = node.open_in_place(duration=1.5)
                node.results['release'] = {'mode': 'in_place_descent',
                                           'settled': ok, 'joint_err': err,
                                           'gripper_state': node.states.get('gripper'),
                                           'at_release_obj_center_ros': at_release_obj,
                                           **node.release_detail}
                node.hold(GRIP_RELEASE, 1.5)
                node.phase('retreat')
                # 退避で上昇する（配置アプローチの高さまで真上へ戻してから ready へ）。
                node.leg('retreat_lift', place_approach_base, GRIP_RELEASE, mode='z', tol=0.03, speed=0.4)
                node.leg('retreat_ready', ready_base, GRIP_RELEASE, mode='z', tol=0.03, speed=0.4)
                node.hold(GRIP_RELEASE, 1.0)
                node.results['cycle_completed'] = True
                node.phase('done')
                node.results['final_joints'] = dict(node.states)
        if failed_leg is not None:
            # C1／C2: 中断を記録し、接続済み・保持中なら定型フローで継続する。
            # 保持していない場合は継続できないため、記録だけ残して終了する。
            rec = node.note_interruption(failed_leg)
            node.phase('interruption')
            holding = rec.get('meas', {}).get('attached') == 1
            if not holding:
                holding = read_attach_event(timeout_s=2.0) is not None
            rec['holding'] = bool(holding)
            if not holding:
                raise SystemExit
            node.hold(GRIP_CLOSE, 0.5)
            node.phase('continuation')
            run_continuation(node)
            node.results['final_joints'] = dict(node.states)
            node.phase('done')
    except SystemExit:
        pass
    finally:
        with open(os.path.join(OUT_DIR, 'phases.json'), 'w') as f:
            json.dump(node.phases, f, indent=2)
        with open(os.path.join(OUT_DIR, 'pick_results.json'), 'w') as f:
            json.dump(node.results, f, indent=2, ensure_ascii=False)
        node.destroy_node()
        rclpy.shutdown()
    return code


if __name__ == '__main__':
    sys.exit(main())
