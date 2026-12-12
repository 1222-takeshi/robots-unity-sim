"""関節の較正（rad ⇔ PCA9685 のカウント）。YAML から読む。

変換は mini-quadruped ファームウェア（quadruped_nano.ino）の形:

  servo_deg = servo_center_deg + direction * degrees(rad) + offset_deg
  pulse_us  = pulse_min_us + (pulse_max_us - pulse_min_us) * servo_deg / 180
  counts    = pulse_us を 12 bit カウントへ（pca9685.us_to_counts）

offset_deg は関節ごとの取り付けオフセット。膝には共通の knee_offset_deg
（既定 -25°、ファームウェアの KNEE_OFFSET）を読み込み時に加えた実効値を持つ。
min_rad / max_rad は送る目標の範囲（URDF の limit 以内にする）。位置 limit の
正は較正側にある（設計メモ §4.3、SO-101 の parameter_profiles.md §6.3 と同じ原則）。
角度→パルス変換の量（servo_center_deg 等）は較正ファイル側の正で、
個体プロファイル（profile.py）には複製しない。
"""
import math
from dataclasses import dataclass

import yaml

from quadruped_hardware import pca9685

SERVO_RANGE_DEG = 180.0   # pulse_min_us..pulse_max_us が張るサーボ角の範囲（ファームウェアの 0..180°）


@dataclass(frozen=True)
class PulseConfig:
    """角度→パルス変換の共通量（較正ファイルの joints の外に書く）。"""
    servo_center_deg: float = 90.0
    pulse_min_us: float = 500.0
    pulse_max_us: float = 2500.0
    pwm_freq_hz: float = 50.0
    knee_offset_deg: float = -25.0


@dataclass(frozen=True)
class JointCalibration:
    name: str
    channel: int
    direction: int
    offset_deg: float     # 膝は knee_offset_deg を加えた実効値
    min_rad: float
    max_rad: float
    pulse: PulseConfig

    @property
    def is_knee(self):
        return self.name.endswith('_knee')

    def to_counts(self, rad, clamp=True):
        """rad をカウントにする。clamp=False は目標範囲 [min_rad, max_rad] に
        切り詰めない（範囲の少し外にいる関節の現在位置を、境界へ飛ばさず書くため）。
        サーボ角 0..180° と カウント 0..4095 には常に収める。"""
        if clamp:
            rad = self.clamp(rad)
        deg = (self.pulse.servo_center_deg
               + self.direction * math.degrees(rad) + self.offset_deg)
        deg = min(max(deg, 0.0), SERVO_RANGE_DEG)
        us = self.pulse.pulse_min_us + (
            (self.pulse.pulse_max_us - self.pulse.pulse_min_us)
            * deg / SERVO_RANGE_DEG)
        return pca9685.us_to_counts(us, self.pulse.pwm_freq_hz)

    def to_rad(self, counts):
        """カウントを rad へ（to_counts の逆。カウントの量子化ぶんの誤差は残る）。"""
        us = pca9685.counts_to_us(counts, self.pulse.pwm_freq_hz)
        deg = ((us - self.pulse.pulse_min_us)
               / (self.pulse.pulse_max_us - self.pulse.pulse_min_us)
               * SERVO_RANGE_DEG)
        return self.direction * math.radians(
            deg - self.pulse.servo_center_deg - self.offset_deg)

    def contains(self, rad, tol_rad=0.02):
        """範囲 [min_rad, max_rad] の中か（カウントの量子化のため tol_rad の余裕を見る）。"""
        return self.min_rad - tol_rad <= rad <= self.max_rad + tol_rad

    def clamp(self, rad):
        return min(max(rad, self.min_rad), self.max_rad)


def _pulse_config(data):
    try:
        cfg = PulseConfig(
            servo_center_deg=float(data.get('servo_center_deg', 90.0)),
            pulse_min_us=float(data.get('pulse_min_us', 500.0)),
            pulse_max_us=float(data.get('pulse_max_us', 2500.0)),
            pwm_freq_hz=float(data.get('pwm_freq_hz', 50.0)),
            knee_offset_deg=float(data.get('knee_offset_deg', -25.0)))
    except (TypeError, ValueError) as e:
        raise ValueError(f'pulse conversion: {e!r}') from e
    if not (math.isfinite(cfg.pulse_min_us) and math.isfinite(cfg.pulse_max_us)
            and 0.0 < cfg.pulse_min_us < cfg.pulse_max_us):
        raise ValueError('need finite 0 < pulse_min_us < pulse_max_us')
    if not (math.isfinite(cfg.pwm_freq_hz) and cfg.pwm_freq_hz > 0):
        raise ValueError('pwm_freq_hz must be finite and > 0')
    if not (math.isfinite(cfg.servo_center_deg)
            and math.isfinite(cfg.knee_offset_deg)):
        raise ValueError('servo_center_deg and knee_offset_deg must be finite')
    return cfg


def parse(data):
    """YAML を読んだ dict から [JointCalibration]（YAML の並び）を返す。形が違えば ValueError。

    形:  calibrated: false        # true にするまで、実機のバスは開かない（mock は開ける）
         servo_center_deg: 90.0
         pulse_min_us: 500.0
         pulse_max_us: 2500.0
         pwm_freq_hz: 50.0
         knee_offset_deg: -25.0
         joints:
           - {name: fl_hip_pitch, channel: 0, direction: 1, offset_deg: 0.0,
              min_rad: -1.5708, max_rad: 1.5708}
    """
    if (not isinstance(data, dict) or not isinstance(data.get('joints'), list)
            or not data['joints']):
        raise ValueError("calibration needs a non-empty 'joints' list")
    pulse = _pulse_config(data)
    out, names, channels = [], set(), set()
    for i, j in enumerate(data['joints']):
        try:
            name = str(j['name'])
            offset = float(j['offset_deg'])
            if name.endswith('_knee'):
                offset += pulse.knee_offset_deg   # 膝の共通オフセット（ファームウェアの KNEE_OFFSET）
            cal = JointCalibration(
                name=name, channel=int(j['channel']),
                direction=int(j['direction']), offset_deg=offset,
                min_rad=float(j['min_rad']), max_rad=float(j['max_rad']),
                pulse=pulse)
        except (KeyError, TypeError, ValueError) as e:
            raise ValueError(f'joint {i}: {e!r}') from e
        if not 0 <= cal.channel <= pca9685.MAX_CHANNEL:
            raise ValueError(f'{cal.name}: channel must be 0..{pca9685.MAX_CHANNEL}')
        if cal.direction not in (-1, 1):
            raise ValueError(f'{cal.name}: direction must be 1 or -1')
        if not math.isfinite(cal.offset_deg):
            raise ValueError(f'{cal.name}: offset_deg must be finite')
        if not (math.isfinite(cal.min_rad) and math.isfinite(cal.max_rad)
                and cal.min_rad < cal.max_rad):
            raise ValueError(f'{cal.name}: need finite min_rad < max_rad')
        if cal.name in names or cal.channel in channels:
            raise ValueError(f'{cal.name}: duplicate name or channel')
        names.add(cal.name)
        channels.add(cal.channel)
        out.append(cal)
    return out


def load(path):
    """(joints, meta) を返す。meta = {'calibrated': bool, 'pulse': PulseConfig}。"""
    with open(path, 'r') as f:
        data = yaml.safe_load(f)
    joints = parse(data)
    return joints, {'calibrated': bool(data.get('calibrated', False)),
                    'pulse': joints[0].pulse}
