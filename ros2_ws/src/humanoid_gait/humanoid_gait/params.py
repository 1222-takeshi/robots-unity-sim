"""歩容パラメータの読み元。

歩容パラメータの置き場（制御・シナリオ側か、個体プロファイルに寄せるか）
は設計上の判断事項で未決定。そのため読み元は差し替え可能な形にし、優先順位は

  コード既定値（GaitConfig の値）
  ← YAML ファイル（load_config_file。config/gait_params.yaml が同梱の例）
  ← ROS パラメータ（各ノードが上の値を既定値として宣言し、上書きを受ける）

とする。判断が決まれば、この優先順位の差し替えで済む
（Q-6の quadruped_gait/params.py と同じ扱い）。

サーボ変換の較正（direction / offset / min・max）はここには含めない。
較正値はドライバ側の較正ファイル（humanoid_hardware 側、H-2 の原則）が
正であり、歩容パラメータとは分ける。
"""
import math

from humanoid_gait.gait import GaitConfig

# 読み元として差し替え可能な項目。キーは YAML / ROS パラメータで共通の名前。
# 歩容の位相まわりの量のみ（較正値・軌跡の形は含めない。モジュール冒頭参照）。
FIELDS = ('steps_per_cycle', 'phase_offset')


def values_from_config(cfg):
    """GaitConfig から FIELDS の値の辞書を取り出す。"""
    return {
        'steps_per_cycle': cfg.steps_per_cycle,
        'phase_offset': list(cfg.phase_offset),
    }


def default_values():
    """コード既定値（GaitConfig の既定値）と同値の辞書を返す。"""
    return values_from_config(GaitConfig())


def config_from_values(values):
    """値の辞書（FIELDS の部分集合可）から GaitConfig を作る。

    未知のキーと型・範囲の不正には ValueError を投げる。
    """
    unknown = sorted(set(values) - set(FIELDS))
    if unknown:
        raise ValueError(f'unknown gait parameter(s): {unknown}')
    merged = default_values()
    merged.update(values)

    cfg = GaitConfig()
    steps = merged['steps_per_cycle']
    if int(steps) != steps or int(steps) <= 0:
        raise ValueError(f'steps_per_cycle must be a positive integer, got {steps!r}')
    cfg.steps_per_cycle = int(steps)
    phase_offset = [float(v) for v in merged['phase_offset']]
    if len(phase_offset) != 2 or not all(math.isfinite(v) for v in phase_offset):
        raise ValueError('phase_offset must be 2 finite numbers (LEFT, RIGHT)')
    cfg.phase_offset = phase_offset
    return cfg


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
