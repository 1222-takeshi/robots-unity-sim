"""閉じゲート時の行動チャンク破棄（実行規則）の単体テスト。

torch / lerobot は読まない。方策は _queues を持つ偽物で代用する。
"""

from collections import deque

import pytest

from so101_rl_env.eval_vla import discard_action_chunk


class _FakePolicy:
    def __init__(self, actions):
        self._queues = {'action': deque(actions)}


def test_discard_action_chunk_clears_queue_and_returns_count():
    policy = _FakePolicy([1, 2, 3])
    assert discard_action_chunk(policy) == 3
    assert len(policy._queues['action']) == 0


def test_discard_action_chunk_empty_queue_returns_zero():
    policy = _FakePolicy([])
    assert discard_action_chunk(policy) == 0
    assert len(policy._queues['action']) == 0


def test_discard_action_chunk_without_queues_raises():
    class _NoQueues:
        pass

    with pytest.raises(RuntimeError):
        discard_action_chunk(_NoQueues())


def test_discard_action_chunk_without_action_key_raises():
    class _WrongQueues:
        _queues = {'observation.state': deque([1])}

    with pytest.raises(RuntimeError):
        discard_action_chunk(_WrongQueues())


def test_gate_discard_chunk_requires_close_gate_radius():
    from so101_rl_env.eval_vla import main

    with pytest.raises(SystemExit):
        main(['--checkpoint', 'checkpoint', '--tasks', 'tasks.json',
              '--out', 'result.json', '--gate-discard-chunk'])
