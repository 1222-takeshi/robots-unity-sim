"""二足歩容生成の置き場（骨格）。

歩容生成（二足固有の実装）は本モジュールの差し込み点に置く。本 Issue
の範囲は骨格と /cmd_vel 契約への接続までで、生成アルゴリズムの
作り込みは含まない。差し込み点は次の2段に分けてある:

  位相 -> foot_target()      : その位相での足先目標（中立位置からの変位）
        -> leg_joint_positions() : 足先目標から脚6関節の角度への変換（IK）

骨格の現実装はどちらも中立（変位なし・URDF のゼロ姿勢）を返し、ノードは
関節契約の形式（関節名・単位 [rad]・周期）どおりの指令を出し続ける。
歩行が成立するかどうかは新しい物差しになるため、ここでは扱わない
（実装段階の最初の論点として分離。確認方法どおり）。

関節の並びと名前は humanoid_description の URDF が正。歩容ノードが扱う
のは両脚の12関節で、上半身（腰・腕・頭）は歩容生成の範囲外とする
（腕は H-5 の範囲。腰・頭は現段階では指令を出さない）。

安全状態の内容（現在位置保持／伏せ姿勢への移行／即トルク OFF）は設計上の
判断事項で未決定のため、safe_state_positions() を差し替え点として残す。
骨格の現実装は中立姿勢（ゼロ姿勢）を返す。決まったらこの関数の置き換え
で済む形にしてある（安全コアの共通部の形＝鮮度切れで安全状態へ、は
gait_node.py 側が継承する）。
"""
import math
from enum import IntEnum


class Leg(IntEnum):
    """脚の添字。JOINT_NAMES の並び（左脚→右脚）と一致する。"""
    LEFT = 0
    RIGHT = 1


LEG_COUNT = 2
JOINTS_PER_LEG = 6

# 脚関節の並び（1脚分）。humanoid_description の URDF の関節名の接尾辞。
LEG_JOINT_SUFFIXES = ('hip_yaw', 'hip_roll', 'hip_pitch', 'knee_pitch',
                      'ankle_pitch', 'ankle_roll')

_SIDE_PREFIX = ('left_', 'right_')

# /joint_commands の関節名（URDF の並び順、両脚12関節）。
JOINT_NAMES = [prefix + suffix
               for prefix in _SIDE_PREFIX
               for suffix in LEG_JOINT_SUFFIXES]

JOINT_COUNT = LEG_COUNT * JOINTS_PER_LEG


class GaitConfig:
    """歩容パラメータ一式（骨格が使う分のみ）。

    読み元の差し替えは params.py が担う（置き場は判断事項のため固定
    しない。Q-6の quadruped_gait と同じ扱い）。

    steps_per_cycle は位相の刻みで、1周期の長さはノードの周期
    （rate_hz、既定 50 Hz）との組み合わせで決まる。phase_offset は
    脚ごとの位相ずらし [cycle] で、二足の既定は左右で半周期ずらす。
    足先軌跡の形（歩幅・足上げ高さ等）は生成アルゴリズム側の論点で、
    骨格のパラメータには含めない（作り込みの段階で足す）。
    """

    def __init__(self):
        self.steps_per_cycle = 100          # 1周期のサンプル数
        self.phase_offset = [0.0, 0.5]      # 脚順 LEFT / RIGHT [cycle]


def foot_target(phase, leg, cfg):
    """位相に対する足先目標（中立位置からの変位）を返す差し込み点。

    返り値は (前後変位, 上下変位) [m]。中立位置は「足先が股の真下で
    脚がまっすぐ伸びた位置」。歩容生成の作り込みでは、ここに支持期・
    遊脚期の足先軌跡（位相 -> 足先の前後・上下の動き）を実装する。

    骨格の現実装は変位なし (0.0, 0.0) を返す（脚は中立のまま）。
    phase は [0, 1) の値に正規化してから使う。
    """
    phase = phase - math.floor(phase)
    return (0.0, 0.0)


def leg_joint_positions(target, leg, cfg):
    """足先目標から脚6関節の指令 [rad] への変換の差し込み点。

    返り値は LEG_JOINT_SUFFIXES の順の6値。作り込みでは、ここに脚の
    IK（股3軸・膝1軸・足首2軸、humanoid_description の脚テンプレート）
    を実装する。到達不能な目標への扱いも、この変換の範囲で決める。

    骨格の現実装は URDF のゼロ姿勢（全関節 0 rad = 直立）を返す。
    """
    return [0.0] * JOINTS_PER_LEG


def joint_positions_for_phase(cfg, phase):
    """位相に対する12関節の指令 [rad]（JOINT_NAMES の順）。

    脚ごとに phase_offset を加えた位相で足先目標を作り、関節角へ
    変換してつなげる。位相の進行と差し込み点の呼び分けは骨格側が持ち、
    生成アルゴリズムは差し込み点の中身だけを置き換える。
    """
    positions = []
    for leg in (Leg.LEFT, Leg.RIGHT):
        target = foot_target(phase + cfg.phase_offset[int(leg)], leg, cfg)
        positions.extend(leg_joint_positions(target, leg, cfg))
    return positions


def safe_state_positions(cfg):
    """安全状態の関節指令 [rad]（JOINT_NAMES の順）。差し替え点。

    安全状態の内容（現在位置保持／伏せ姿勢への移行／即トルク OFF）は
    設計上の判断事項で未決定（二足では 4脚とは別に決める。土台設計 §6.1、
    補足 §3）。骨格の現実装は中立姿勢（URDF のゼロ姿勢、全関節 0 rad）
    を返し、ノードは指令なし・鮮度切れのときにこの値を出し続ける。
    内容が決まったら、この関数の置き換えで済む形にしてある。
    """
    return [0.0] * JOINT_COUNT
