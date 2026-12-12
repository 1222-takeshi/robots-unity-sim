"""トロット歩容生成。mini-quadruped の参照実装 `software/gait.hpp` /
`gait.cpp` の移植。数値挙動（単位・既定値・計算順序）は参照実装のまま。

- 対角ペア（FL+RR / FR+RL）が位相差 0.5 で動く。
- 足先軌跡: 支持期は地面に沿って直線、遊脚期は楕円の上半分
  （半軸は水平 stride/2、垂直 step_height）。
- generate_cycle() の出力はサーボ角 [deg] の1周期分（steps_per_cycle 行 ×
  8 列）。列順は [FL hip, FL knee, FR hip, FR knee,
                  RL hip, RL knee, RR hip, RR knee]。

サーボ角への変換:
  servo_deg = servo_center + dir * joint_deg + offset
dir / offset は取り付け向きと組立誤差を吸収する較正パラメータ。ROS 側では
この変換はドライバ側の較正（quadruped_hardware の calibration）が担うため、
歩容ノードは to_servo_angles を使わず、関節角（leg_joint_angles）を
/joint_commands [rad] へ変換して出す。to_servo_angles は参照実装との
数値照合（検証テスト）のために移植してある。
"""
import math
from enum import IntEnum

from quadruped_gait.leg_ik import LegGeometry, inverse_kinematics

_RAD_TO_DEG = 180.0 / math.pi


class Leg(IntEnum):
    """脚の添字。generate_cycle() のサーボ列順と一致する。"""
    FL = 0
    FR = 1
    RL = 2
    RR = 3


LEG_COUNT = 4
SERVO_COUNT = 8

_LEG_NAMES = ('FL', 'FR', 'RL', 'RR')


def leg_name(leg):
    return _LEG_NAMES[int(leg)]


class GaitConfig:
    """歩容パラメータ一式。既定値は参照実装の GaitConfig と同じ。

    読み元の差し替えは params.py が担う（当面はこの既定値＝参照実装の値）。
    """

    def __init__(self):
        self.geo = LegGeometry()
        self.hip_height = 95.0    # 股高 = 足先 z（真下）[mm]
        self.stride = 36.0        # 1周期の足先移動量、前後 [mm]
        self.step_height = 14.0   # 遊脚期の足先の持ち上げ [mm]
        self.duty = 0.5           # 支持期の割合（トロットは 0.5）
        self.steps_per_cycle = 40  # 1周期のサンプル数
        self.direction = 1.0      # +1: 前進、-1: 後退
        self.turn = 0.0           # -1..+1: 左右の stride 配分。
        # 左脚は (1-turn)、右脚は (1+turn) 倍。turn > 0 で左旋回。
        self.elbow_sign = +1      # 膝の向き（leg_ik と同じ）

        # トロットの位相オフセット（1周期に対する割合、Leg の添字順）。
        # FL と RR が同位相、FR と RL は 0.5 ずれる。
        self.phase_offset = [0.0, 0.5, 0.5, 0.0]

        # サーボ変換の較正パラメータ（実機で調整する値、Leg の添字順）。
        # ROS 側ではドライバ側の較正が正で、ここは参照実装との照合用。
        self.servo_center = 90.0
        self.hip_dir = [1.0, 1.0, 1.0, 1.0]
        self.knee_dir = [1.0, 1.0, 1.0, 1.0]
        self.hip_offset = [0.0, 0.0, 0.0, 0.0]
        self.knee_offset = [-25.0, -25.0, -25.0, -25.0]


def _stride_for(leg, cfg):
    left = leg in (Leg.FL, Leg.RL)
    return cfg.stride * (1.0 - cfg.turn) if left else cfg.stride * (1.0 + cfg.turn)


def _foot_position_stride(phase, cfg, stride):
    u = math.fmod(phase, 1.0)
    if u < 0.0:
        u += 1.0
    half = stride / 2.0
    if u < cfg.duty:
        # 支持期: +half -> -half を等速（胴体が前へ進む）。
        x = half - stride * (u / cfg.duty)
        lift = 0.0
    else:
        # 遊脚期: 楕円の上半分（-half -> +half）。
        v = (u - cfg.duty) / (1.0 - cfg.duty)
        x = -half * math.cos(math.pi * v)
        lift = cfg.step_height * math.sin(math.pi * v)
    return (cfg.direction * x, cfg.hip_height - lift)


def foot_position(phase, cfg, leg=None):
    """位相 [0,1) -> 足先目標 (x, z) [mm]（股相対、z は下向き +）。

    leg を渡すと cfg.turn による左右の stride 配分を適用する。
    """
    if leg is None:
        return _foot_position_stride(phase, cfg, cfg.stride)
    return _foot_position_stride(phase, cfg, _stride_for(leg, cfg))


def leg_joint_angles(phase, cfg, leg=None):
    """位相 -> 1脚の関節角 (a1, a2) [deg]。"""
    x, z = foot_position(phase, cfg, leg)
    a1, a2 = inverse_kinematics(x, z, cfg.geo, cfg.elbow_sign)
    return (a1 * _RAD_TO_DEG, a2 * _RAD_TO_DEG)


def to_servo_angles(leg, a1_deg, a2_deg, cfg):
    """関節角 [deg] -> サーボ指令角 [deg]（hip, knee）。"""
    i = int(leg)
    hip = cfg.servo_center + cfg.hip_dir[i] * a1_deg + cfg.hip_offset[i]
    knee = cfg.servo_center + cfg.knee_dir[i] * a2_deg + cfg.knee_offset[i]
    return (hip, knee)


def generate_cycle(cfg):
    """サーボ目標角 [deg] の1周期分: steps_per_cycle 行 × 8 列のリスト。"""
    out = []
    for i in range(cfg.steps_per_cycle):
        base_phase = i / cfg.steps_per_cycle
        row = [0.0] * SERVO_COUNT
        for j in range(LEG_COUNT):
            leg = Leg(j)
            a1, a2 = leg_joint_angles(base_phase + cfg.phase_offset[j], cfg, leg)
            hip, knee = to_servo_angles(leg, a1, a2, cfg)
            row[2 * j] = hip
            row[2 * j + 1] = knee
        out.append(row)
    return out


def generate_foot_positions(cfg):
    """足先軌跡の1周期分: steps_per_cycle 行 × 4脚の (x, z) [mm]。検証用。"""
    out = []
    for i in range(cfg.steps_per_cycle):
        base_phase = i / cfg.steps_per_cycle
        out.append([foot_position(base_phase + cfg.phase_offset[j], cfg, Leg(j))
                    for j in range(LEG_COUNT)])
    return out
