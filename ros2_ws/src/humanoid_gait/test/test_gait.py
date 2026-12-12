"""歩容生成の骨格（gait.py）: 差し込み点と関節契約の形の確認。

歩行が成立するかどうかは新しい物差しになるため確認に含めない
（確認方法どおり）。ここで見るのは、位相の進行と脚ごとの
位相ずらしが差し込み点へ渡ること、出力が関節契約の形式（関節名・
個数・単位 [rad]）どおりであること、安全状態の差し替え点が中立姿勢を
返すこと。
"""
from humanoid_gait import gait
from humanoid_gait.gait import GaitConfig, Leg


def test_joint_names_match_urdf_leg_order():
    # humanoid_description の URDF の脚関節の並び（左脚→右脚、各6関節）。
    assert gait.JOINT_NAMES == [
        'left_hip_yaw', 'left_hip_roll', 'left_hip_pitch', 'left_knee_pitch',
        'left_ankle_pitch', 'left_ankle_roll',
        'right_hip_yaw', 'right_hip_roll', 'right_hip_pitch',
        'right_knee_pitch', 'right_ankle_pitch', 'right_ankle_roll']
    assert len(gait.JOINT_NAMES) == gait.JOINT_COUNT == 12


def test_skeleton_returns_neutral_for_any_phase():
    cfg = GaitConfig()
    for i in range(cfg.steps_per_cycle):
        positions = gait.joint_positions_for_phase(cfg, i / cfg.steps_per_cycle)
        assert len(positions) == gait.JOINT_COUNT
        # 骨格の差し込み点は中立（URDF のゼロ姿勢）を返す。
        assert positions == [0.0] * gait.JOINT_COUNT


def test_phase_offset_reaches_each_leg(monkeypatch):
    # 脚ごとの位相ずらしが foot_target の差し込み点へ渡ることの確認。
    seen = {}

    def fake_foot_target(phase, leg, cfg):
        seen[int(leg)] = phase
        return (0.0, 0.0)

    monkeypatch.setattr(gait, 'foot_target', fake_foot_target)
    cfg = GaitConfig()
    gait.joint_positions_for_phase(cfg, 0.25)
    assert seen[Leg.LEFT] == 0.25
    assert seen[Leg.RIGHT] == 0.75  # 0.25 + phase_offset 0.5


def test_foot_target_normalizes_phase():
    cfg = GaitConfig()
    assert gait.foot_target(1.25, Leg.LEFT, cfg) == gait.foot_target(0.25, Leg.LEFT, cfg)
    assert gait.foot_target(-0.5, Leg.RIGHT, cfg) == gait.foot_target(0.5, Leg.RIGHT, cfg)


def test_safe_state_is_neutral_and_full_width():
    cfg = GaitConfig()
    positions = gait.safe_state_positions(cfg)
    assert len(positions) == gait.JOINT_COUNT
    assert positions == [0.0] * gait.JOINT_COUNT
