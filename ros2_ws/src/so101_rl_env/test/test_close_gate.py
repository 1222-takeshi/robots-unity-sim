"""分類ヘッドのラベル組み立てとゲート制御の単体テスト。

第11ラウンド段階Bの事前登録（事前登録記録（ミラーには含めない））で
固定した定義を固定する。torch / lerobot は読まない（CI の
pytest 環境に無いため）。分類ヘッド本体（close_head.py）の
torch 側は、torch がある環境でのみ importorskip で確認する。
"""

import numpy as np
import pytest

from so101_rl_env.act_common import (GripperGateController,
                                     build_close_label_table,
                                     close_label_pos_weight)


def _episode(gripper_action, gripper_state):
    n = len(gripper_action)
    return (np.zeros(n, dtype=int), np.arange(n),
            np.asarray(gripper_action, dtype=float),
            np.asarray(gripper_state, dtype=float))


def test_close_labels_marks_close_to_open_interval():
    # 閉指令は frame 3 から、閉状態は frame 5 から、開指令は
    # frame 8 から。ラベルは [3, 8) が 1。
    ga = [0, 0, 0, 0.04, 0.04, 0.04, 0, 0, -0.04, -0.04, 0]
    gs = [0, 0, 0, 0.04, 0.08, 0.84, 0.88, 0.88, 0.84, 0.4, 0.0]
    labels = build_close_label_table(*_episode(ga, gs))
    assert labels.tolist() == [0, 0, 0, 1, 1, 1, 1, 1, 0, 0, 0]


def test_close_labels_without_open_run_to_end():
    ga = [0, 0, 0.04, 0.04, 0]
    gs = [0, 0, 0.04, 0.84, 0.9]
    labels = build_close_label_table(*_episode(ga, gs))
    assert labels.tolist() == [0, 0, 1, 1, 1]


def test_close_labels_without_close_are_all_zero():
    ga = [0, 0, 0, 0]
    gs = [0, 0, 0, 0]
    labels = build_close_label_table(*_episode(ga, gs))
    assert labels.tolist() == [0, 0, 0, 0]


def test_close_labels_multiple_episodes_unordered_rows():
    # 2エピソード分を、行を混ぜて渡しても組み立てられる。
    ga1 = [0, 0.04, 0.04, -0.04]
    gs1 = [0, 0.04, 0.84, 0.4]
    ga2 = [0, 0, 0]
    gs2 = [0, 0, 0]
    ep = np.array([1, 0, 1, 0, 1, 0, 1])
    fi = np.array([2, 0, 3, 1, 0, 2, 1])
    ga = np.array([ga1[2], ga2[0], ga1[3], ga2[1], ga1[0], ga2[2],
                   ga1[1]])
    gs = np.array([gs1[2], gs2[0], gs1[3], gs2[1], gs1[0], gs2[2],
                   gs1[1]])
    labels = build_close_label_table(ep, fi, ga, gs)
    # ep1 (ga1): close_start=1, open_start=3 → [0, 1, 1, 0]
    # ep0 (ga2): 閉指令なし → [0, 0, 0]
    expected = {(1, 0): 0, (1, 1): 1, (1, 2): 1, (1, 3): 0,
                (0, 0): 0, (0, 1): 0, (0, 2): 0}
    for row, (e, f) in enumerate(zip(ep.tolist(), fi.tolist())):
        assert labels[row] == expected[(e, f)]


def test_close_label_pos_weight_clips():
    labels = np.array([1.0] * 10 + [0.0] * 90, dtype=np.float32)
    assert close_label_pos_weight(labels) == 9.0
    labels = np.array([1.0] + [0.0] * 100, dtype=np.float32)
    assert close_label_pos_weight(labels) == 20.0
    labels = np.zeros(10, dtype=np.float32)
    assert close_label_pos_weight(labels) == 1.0


def test_gate_controller_hysteresis_and_clip():
    gate = GripperGateController()
    # 確率が theta_on 未満では開のまま、増分は開目標への引き戻し。
    inc = gate.update(0.59, 0.3)
    assert not gate.closed_target
    assert inc == pytest.approx(-0.04)  # 0.0 - 0.3 を -0.04 で切り詰め
    # theta_on 以上で閉へ切り替わり、増分は +0.04 に切り詰める。
    inc = gate.update(0.6, 0.3)
    assert gate.closed_target
    assert inc == pytest.approx(0.04)
    # ヒステリシス帯（theta_off < p < theta_on）では閉を維持。
    inc = gate.update(0.5, 0.9)
    assert gate.closed_target
    assert inc == pytest.approx(0.04)  # 1.0 - 0.9 = 0.1 → 0.04
    # theta_off 以下で開へ戻る。
    inc = gate.update(0.4, 0.9)
    assert not gate.closed_target
    assert inc == pytest.approx(-0.04)
    # 目標に近い場合は切り詰めない。
    gate.reset()
    assert not gate.closed_target
    inc = gate.update(0.0, 0.01)
    assert inc == pytest.approx(-0.01)


def test_close_head_net_shapes_and_roundtrip(tmp_path):
    torch = pytest.importorskip('torch')
    from so101_rl_env.close_head import (CloseHeadNet, load_close_head,
                                         save_close_head)

    net = CloseHeadNet(input_dim=16, chunk_size=100, hidden_dim=32)
    out = net(torch.zeros(4, 16))
    assert out.shape == (4, 100)
    ckpt = tmp_path / 'ckpt'
    ckpt.mkdir()
    save_close_head(str(ckpt / 'close_head.pt'), net,
                    theta_on=0.6, theta_off=0.4)
    loaded, config = load_close_head(str(ckpt), device='cpu')
    assert config['input_dim'] == 16
    assert config['chunk_size'] == 100
    assert config['theta_on'] == 0.6
    assert config['theta_off'] == 0.4
    out2 = loaded(torch.zeros(2, 16))
    assert out2.shape == (2, 100)
