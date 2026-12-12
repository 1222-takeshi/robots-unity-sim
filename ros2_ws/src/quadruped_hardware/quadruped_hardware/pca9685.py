"""PCA9685 の定数とパルス変換（レジスタの再現は含めない）。

mini-quadruped 実機の一次情報（software/firmware/quadruped_nano/quadruped_nano.ino）:
PCA9685 は 50 Hz で駆動し、パルス 500 µs = 0°、2500 µs = 180°。
カウントは 12 bit（0..4095）で、周期に対するパルス幅の割合になる:

  counts = pulse_us * 4096 * freq_hz / 1_000_000

本モジュールはこの換算だけを持つ。レジスタマップの再現は設計メモ
（4脚用・ヒューマノイド用シミュレーション土台の設計）§8 の判断事項7で、
含めないことにした。判断後に足せるよう、変換だけをここに分離してある。
"""
COUNTS = 4096            # 12 bit
MAX_CHANNEL = 15


def us_to_counts(pulse_us, freq_hz):
    """パルス幅 [µs] を 12 bit カウントへ（0..4095 に収める）。"""
    counts = round(pulse_us * COUNTS * freq_hz / 1_000_000.0)
    return min(max(counts, 0), COUNTS - 1)


def counts_to_us(counts, freq_hz):
    """12 bit カウントをパルス幅 [µs] へ。"""
    return counts * 1_000_000.0 / (COUNTS * freq_hz)
