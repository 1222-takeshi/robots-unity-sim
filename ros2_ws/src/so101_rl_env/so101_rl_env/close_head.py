"""グリッパの閉開始の分類ヘッド（第11ラウンド段階B）。

設計は 事前登録記録（ミラーには含めない） の第11ラウンド段階Bの
事前登録どおり:

- ACT とは独立した小規模な MLP ヘッドで、方策と同じ前処理
  済み観測の連結（observation.state ＋
  observation.environment_state）を入力とし、チャンク長
  ぶんのロジット（各オフセットで「教師のグリッパ目標状態が
  閉である確率」）を出す。学習は train_act.py が ACT と
  同じループで行い、ラベルは act_common.
  build_close_label_table がデータセットの列から組み立てる。
- 実行時は HeadedPolicyExecutor が ACTPolicy を包み、
  チャンクの先頭 n_action_steps ぶんの行動と確率を対で
  キューに積む。各ステップでは act_common.
  GripperGateController のヒステリシスで目標状態を決め、
  グリッパ増分は目標関節値から作る（ACT のグリッパ出力は
  使わない）。アーム 5 次元は ACT の出力をそのまま使う。
- チェックポイントに close_head.pt が無い場合は従来の
  実行（分類ヘッドなし）になる。eval_act.py が有無を見て
  切り替える。

torch / lerobot を使うモジュールのため、import は
train_act.py / eval_act.py（lerobot 専用 venv で実行）から
だけ行う。
"""

import collections
import os

import torch
import torch.nn as nn

from .act_common import (GRIPPER_DIM, POLICY_ENV_KEY, STATE_KEY,
                         GripperGateController)
from .env import MAX_STEP_RAD
from .pickplace import GRIPPER_CLOSED_Q, GRIPPER_OPEN_Q

CLOSE_HEAD_FILENAME = 'close_head.pt'
CLOSE_HEAD_VERSION = 1
DEFAULT_HIDDEN_DIM = 256
DEFAULT_THETA_ON = 0.6
DEFAULT_THETA_OFF = 0.4


class CloseHeadNet(nn.Module):
    """観測の連結からチャンク長のロジットを出す MLP。"""

    def __init__(self, input_dim, chunk_size,
                 hidden_dim=DEFAULT_HIDDEN_DIM):
        super().__init__()
        self.input_dim = int(input_dim)
        self.chunk_size = int(chunk_size)
        self.hidden_dim = int(hidden_dim)
        self.net = nn.Sequential(
            nn.Linear(self.input_dim, self.hidden_dim), nn.ReLU(),
            nn.Linear(self.hidden_dim, self.hidden_dim), nn.ReLU(),
            nn.Linear(self.hidden_dim, self.chunk_size))

    def forward(self, features):
        return self.net(features)


def head_features(batch):
    """前処理済みバッチから分類ヘッドの入力（観測の連結）を作る。"""
    return torch.cat([batch[STATE_KEY], batch[POLICY_ENV_KEY]],
                     dim=-1)


def close_head_config(net, theta_on=DEFAULT_THETA_ON,
                      theta_off=DEFAULT_THETA_OFF):
    """close_head.pt に保存する設定（実行時の方策定義の一部）。"""
    return {'version': CLOSE_HEAD_VERSION,
            'input_dim': net.input_dim,
            'chunk_size': net.chunk_size,
            'hidden_dim': net.hidden_dim,
            'theta_on': float(theta_on),
            'theta_off': float(theta_off),
            'open_q': float(GRIPPER_OPEN_Q),
            'closed_q': float(GRIPPER_CLOSED_Q),
            'max_step_rad': float(MAX_STEP_RAD)}


def save_close_head(path, net, theta_on=DEFAULT_THETA_ON,
                    theta_off=DEFAULT_THETA_OFF):
    torch.save({'state_dict': net.state_dict(),
                'config': close_head_config(net, theta_on, theta_off)},
               path)


def load_close_head(checkpoint_dir, device='cpu'):
    """チェックポイントから分類ヘッドを読む。

    close_head.pt が無ければ (None, None) を返す（従来の
    チェックポイントとの後方互換）。
    """
    path = os.path.join(checkpoint_dir, CLOSE_HEAD_FILENAME)
    if not os.path.isfile(path):
        return None, None
    payload = torch.load(path, map_location=device, weights_only=True)
    config = payload['config']
    net = CloseHeadNet(config['input_dim'], config['chunk_size'],
                       config['hidden_dim'])
    net.load_state_dict(payload['state_dict'])
    net.to(device)
    net.eval()
    return net, config


class HeadedPolicyExecutor:
    """ACTPolicy と分類ヘッドを束ねる実行ラッパ。

    select_action(batch) は ACTPolicy.select_action と同じ
    （正規化済みの）行動を返し、そのステップの確率を控える。
    呼び出し側は後処理（正規化の解除）の後に
    gripper_increment(q_gripper) でグリッパ増分だけを
    差し替える。
    """

    def __init__(self, policy, head, config):
        self.policy = policy
        self.head = head
        self.config = config
        self.controller = GripperGateController(
            theta_on=config['theta_on'], theta_off=config['theta_off'],
            open_q=config['open_q'], closed_q=config['closed_q'],
            max_step=config['max_step_rad'])
        self._queue = collections.deque()
        self._current_prob = 0.0

    def reset(self):
        self.policy.reset()
        self.controller.reset()
        self._queue.clear()
        self._current_prob = 0.0

    def select_action(self, batch):
        if not self._queue:
            with torch.no_grad():
                chunk = self.policy.predict_action_chunk(batch)
                n = self.policy.config.n_action_steps
                chunk = chunk[:, :n]
                probs = torch.sigmoid(
                    self.head(head_features(batch)))[0]
            for i in range(chunk.shape[1]):
                self._queue.append((chunk[:, i], float(probs[i])))
        action, prob = self._queue.popleft()
        self._current_prob = prob
        return action

    def gripper_increment(self, q_gripper):
        """現在のステップの確率からグリッパ増分を作る。"""
        return self.controller.update(self._current_prob,
                                      float(q_gripper))


__all__ = ['CLOSE_HEAD_FILENAME', 'CloseHeadNet', 'HeadedPolicyExecutor',
           'close_head_config', 'head_features', 'load_close_head',
           'save_close_head', 'GRIPPER_DIM']
