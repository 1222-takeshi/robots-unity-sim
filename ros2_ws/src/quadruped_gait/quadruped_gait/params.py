"""歩容パラメータの読み元。

歩容パラメータの置き場（制御・シナリオ側か、個体プロファイルに寄せるか）
は設計上の判断事項で未決定。そのため読み元は差し替え可能な形にし、優先順位は

  コード既定値（= mini-quadruped 参照実装の GaitConfig の値）
  ← YAML ファイル（load_config_file。config/gait_params.yaml が同梱の例）
  ← ROS パラメータ（各ノードが上の値を既定値として宣言し、上書きを受ける）

とする。判断が決まれば、この優先順位の差し替えで済む。

サーボ変換の較正（servo_center / dir / offset）は ROS 側ではドライバ側の
較正ファイル（quadruped_hardware の config/）が正であり、ここには含めない
（gait.GaitConfig 側の同名項目は参照実装との数値照合のために残してある）。
"""
import math

from quadruped_gait.gait import GaitConfig
from quadruped_gait.leg_ik import LegGeometry

# 読み元として差し替え可能な項目。キーは YAML / ROS パラメータで共通の名前。
# 幾何と歩容の量のみ（較正値は含めない。モジュール冒頭参照）。
FIELDS = ('l1_mm', 'l2_mm', 'hip_height_mm', 'stride_mm', 'step_height_mm',
          'duty', 'steps_per_cycle', 'elbow_sign', 'phase_offset')


def values_from_config(cfg):
    """GaitConfig から FIELDS の値の辞書を取り出す。"""
    return {
        'l1_mm': cfg.geo.l1,
        'l2_mm': cfg.geo.l2,
        'hip_height_mm': cfg.hip_height,
        'stride_mm': cfg.stride,
        'step_height_mm': cfg.step_height,
        'duty': cfg.duty,
        'steps_per_cycle': cfg.steps_per_cycle,
        'elbow_sign': cfg.elbow_sign,
        'phase_offset': list(cfg.phase_offset),
    }


def default_values():
    """参照実装の GaitConfig 既定値と同値の辞書を返す。"""
    return values_from_config(GaitConfig())


def config_from_values(values):
    """値の辞書（FIELDS の部分集合可）から GaitConfig を作る。

    未知のキーと型・範囲の不正には ValueError を投げる。歩容生成に使う
    項目だけを差し替え、サーボ変換の較正項目は GaitConfig の既定値のまま。
    """
    unknown = sorted(set(values) - set(FIELDS))
    if unknown:
        raise ValueError(f'unknown gait parameter(s): {unknown}')
    merged = default_values()
    merged.update(values)

    cfg = GaitConfig()
    cfg.geo = LegGeometry(_positive(merged, 'l1_mm'), _positive(merged, 'l2_mm'))
    cfg.hip_height = _positive(merged, 'hip_height_mm')
    cfg.stride = _nonnegative(merged, 'stride_mm')
    cfg.step_height = _nonnegative(merged, 'step_height_mm')
    duty = float(merged['duty'])
    if not 0.0 < duty < 1.0:
        raise ValueError(f'duty must be in (0, 1), got {duty}')
    cfg.duty = duty
    steps = merged['steps_per_cycle']
    if int(steps) != steps or int(steps) <= 0:
        raise ValueError(f'steps_per_cycle must be a positive integer, got {steps!r}')
    cfg.steps_per_cycle = int(steps)
    if merged['elbow_sign'] not in (+1, -1):
        raise ValueError(f"elbow_sign must be +1 or -1, got {merged['elbow_sign']!r}")
    cfg.elbow_sign = int(merged['elbow_sign'])
    phase_offset = [float(v) for v in merged['phase_offset']]
    if len(phase_offset) != 4 or not all(math.isfinite(v) for v in phase_offset):
        raise ValueError('phase_offset must be 4 finite numbers (FL, FR, RL, RR)')
    cfg.phase_offset = phase_offset
    return cfg


def _positive(values, key):
    v = float(values[key])
    if not math.isfinite(v) or v <= 0.0:
        raise ValueError(f'{key} must be a positive finite number, got {v}')
    return v


def _nonnegative(values, key):
    v = float(values[key])
    if not math.isfinite(v) or v < 0.0:
        raise ValueError(f'{key} must be a non-negative finite number, got {v}')
    return v


def load_config_file(path):
    """YAML ファイルから GaitConfig を読む。

    形式は最上位に `gait:` 節を持ち、その下に FIELDS のキーを書く
    （config/gait_params.yaml 参照）。`gait:` 節が無ければ最上位の
    キーをそのまま使う。
    """
    import yaml
    with open(path, 'r') as f:
        data = yaml.safe_load(f) or {}
    if not isinstance(data, dict):
        raise ValueError(f'{path}: top level must be a mapping')
    values = data.get('gait', data)
    if not isinstance(values, dict):
        raise ValueError(f'{path}: gait section must be a mapping')
    return config_from_values(values)
