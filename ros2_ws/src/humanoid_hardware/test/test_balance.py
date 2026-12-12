"""バランスの状態量（重心・支持多角形・支持マージン）の検証（H-3）。

確認方法は Issue の指定どおり「既知の姿勢について、モデルから導出した
重心位置・支持多角形・支持マージンが定義どおりの計算と一致すること」。
期待値は URDF（humanoid_description）の設計値から手計算した解析値と、
テスト側で独立に書いた回転計算で作り、balance.py の実装とは
コードを共有しない。閾値での合否判定は設けない（支持マージンは
参考指標であり、物差しではない）。
"""
import math
from pathlib import Path

import pytest

from humanoid_hardware import balance

TOL = 1e-9

# 設計値（H-1 の URDF が出典。単位は m・kg）
TOTAL_MASS_KG = 34.5
FOOT_X_RANGE = (-0.065, 0.165)      # 足裏ポリゴン（足首軸基準の box 底面）
FOOT_HALF_Y_M = 0.0475
HIP_Y_M = 0.095
HIP_Z_M = -0.020
ANKLE_DROP_M = 0.56                 # 股関節点 -> 足首軸（thigh 0.28 + shank 0.28）

# ゼロ姿勢の重心の手計算（URDF の inertial の写し）:
#   x のモーメント = 両足 2 * 0.7 kg * 0.05 m + 頭 2.4 kg * 0.01 m = 0.094
#   z のモーメント = 脚 2 * (-1.6425) + 腰 0.8 * 0.075 + 胴体 9.0 * 0.295
#                    + 腕 2 * 0.65375 + 首 0.3 * 0.54 + 頭 2.4 * 0.695 = 2.5675
#   y は左右対称で 0
COM_ZERO = (0.094 / TOTAL_MASS_KG, 0.0, 2.5675 / TOTAL_MASS_KG)


def _urdf_path():
    for parent in Path(__file__).resolve().parents:
        cand = (parent / 'ros2_ws' / 'src' / 'humanoid_description'
                / 'urdf' / 'humanoid.urdf')
        if cand.is_file():
            return cand
    raise AssertionError('humanoid_description の URDF が見つかりません')


@pytest.fixture(scope='module')
def model():
    return balance.load_model(_urdf_path())


def test_total_mass(model):
    assert model.total_mass() == pytest.approx(TOTAL_MASS_KG, abs=TOL)


def test_com_zero_posture(model):
    com = model.center_of_mass({})
    assert com == pytest.approx(COM_ZERO, abs=TOL)


def test_sole_polygon_zero_posture(model):
    left = model.sole_polygon('left_foot_link', {})
    assert len(left) == 4
    xs = sorted({round(p[0], 9) for p in left})
    ys = sorted({round(p[1], 9) for p in left})
    assert xs == [round(v, 9) for v in FOOT_X_RANGE]
    assert ys == [round(HIP_Y_M - FOOT_HALF_Y_M, 9), round(HIP_Y_M + FOOT_HALF_Y_M, 9)]
    right = model.sole_polygon('right_foot_link', {})
    ys_r = sorted({round(p[1], 9) for p in right})
    assert ys_r == [round(-HIP_Y_M - FOOT_HALF_Y_M, 9), round(-HIP_Y_M + FOOT_HALF_Y_M, 9)]


def test_support_polygon_zero_posture(model):
    polygon = model.support_polygon({})
    expected = {(round(x, 9), round(y, 9))
                for x in FOOT_X_RANGE
                for y in (-HIP_Y_M - FOOT_HALF_Y_M, HIP_Y_M + FOOT_HALF_Y_M)}
    assert {(round(x, 9), round(y, 9)) for x, y in polygon} == expected


def test_margin_zero_posture(model):
    state = model.balance_state({})
    # 重心投影は多角形の内側。最も近い辺は後方（x = -0.065）の辺
    expected = COM_ZERO[0] - FOOT_X_RANGE[0]
    assert state['support_margin_m'] == pytest.approx(expected, abs=TOL)
    assert state['com'] == pytest.approx(COM_ZERO, abs=TOL)
    assert state['com_projection'] == pytest.approx(COM_ZERO[:2], abs=TOL)


def test_single_foot_support(model):
    """片足だけの支持では、重心投影はその足裏の外（y 方向）にあり負のマージンになる。"""
    state = model.balance_state({}, feet=('left_foot_link',))
    # 左足裏は y in [0.0475, 0.1425]、重心投影の y = 0 なので不足は FOOT_HALF_Y_M 分
    assert state['support_margin_m'] == pytest.approx(-FOOT_HALF_Y_M, abs=TOL)


def _rot_y(point, angle):
    """y 軸まわりの回転（テスト側の独立計算）。"""
    x, y, z = point
    c, s = math.cos(angle), math.sin(angle)
    return (x * c + z * s, y, -x * s + z * c)


def test_hip_pitch_posture(model):
    """両股ピッチ -0.5 rad・両足首ピッチ +0.5 rad（足裏は水平のまま前方へ振る）。

    期待値は股関節点まわりの回転をテスト側で直接計算して作る。
    足裏は水平に戻るため支持多角形は x 方向へ平行移動し、骨盤を固定した
    ままでは重心投影が支持多角形の後方へ外れてマージンは負になる。
    """
    angle = -0.5
    q = {'left_hip_pitch': angle, 'right_hip_pitch': angle,
         'left_ankle_pitch': -angle, 'right_ankle_pitch': -angle}
    state = model.balance_state(q)

    # 足首軸の移動先（股関節点から真下 0.56 m の点を股関節点まわりに回す）
    rel = _rot_y((0.0, 0.0, -ANKLE_DROP_M), angle)
    ankle_x = rel[0]
    ankle_z = HIP_Z_M + rel[2]
    expected_x_range = (ankle_x + FOOT_X_RANGE[0], ankle_x + FOOT_X_RANGE[1])
    xs = sorted({round(p[0], 9) for p in state['support_polygon']})
    assert xs == [round(expected_x_range[0], 9), round(expected_x_range[1], 9)]

    # 重心: 脚の各リンクの重心を股関節点まわりに回す（足は足首まわりの
    # 相殺で向きが戻るため、足の重心は足首の移動先 + 設計オフセット）。
    # (質量, ゼロ姿勢の重心) は URDF の inertial の写し（片脚分）
    leg_links = [
        (0.4, (0.0, HIP_Y_M, HIP_Z_M)),            # hip_yaw_link（股関節点上）
        (0.4, (0.0, HIP_Y_M, HIP_Z_M)),            # hip_roll_link（同一点）
        (2.4, (0.0, HIP_Y_M, HIP_Z_M - 0.14)),     # thigh
        (1.5, (0.0, HIP_Y_M, HIP_Z_M - 0.42)),     # shank
        (0.25, (0.0, HIP_Y_M, HIP_Z_M - ANKLE_DROP_M)),  # ankle_pitch_link
    ]
    # 上半身は不変で、x モーメントを持つのは頭（2.4 kg * 0.01 m）だけ
    moment_x = 2.4 * 0.01
    hip = (0.0, HIP_Y_M, HIP_Z_M)
    for mass, com_zero in leg_links:
        rel_p = tuple(com_zero[i] - hip[i] for i in range(3))
        rotated = _rot_y(rel_p, angle)
        moment_x += 2 * mass * (hip[0] + rotated[0])
    # 足: 重心は足首の移動先 + (0.05, 0, -0.045)（向きが戻るためオフセットはそのまま）
    foot_com_x = ankle_x + 0.05
    moment_x += 2 * 0.7 * foot_com_x
    expected_com_x = moment_x / TOTAL_MASS_KG
    assert state['com'][0] == pytest.approx(expected_com_x, abs=1e-9)
    # 重心投影は支持多角形の後方（x の小さい側）の外。マージンはその距離に負号
    expected_margin = -(expected_x_range[0] - expected_com_x)
    assert state['support_margin_m'] == pytest.approx(expected_margin, abs=1e-9)
    assert ankle_z < HIP_Z_M  # 足首は下がった位置に来る（回転の向きの確認）


def test_support_margin_geometry():
    """符号規約そのものの確認（stability_check の流儀）。"""
    square = [(0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0)]  # 反時計回り
    assert balance.support_margin((0.5, 0.5), square) == pytest.approx(0.5)
    assert balance.support_margin((0.5, 0.25), square) == pytest.approx(0.25)
    assert balance.support_margin((1.5, 0.5), square) == pytest.approx(-0.5)
    assert balance.support_margin((0.5, -0.25), square) == pytest.approx(-0.25)
    # 線分へ退化した場合は絶対距離
    assert balance.support_margin((0.5, 0.3), [(0.0, 0.0), (1.0, 0.0)]) == pytest.approx(0.3)
    # 1点の場合はその点までの距離に負号
    assert balance.support_margin((3.0, 4.0), [(0.0, 0.0)]) == pytest.approx(-5.0)
    # 領域が無ければ None
    assert balance.support_margin((0.0, 0.0), []) is None
