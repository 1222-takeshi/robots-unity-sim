"""R-06 の ROS 非依存の部品（安全処理）の試験。"""
import math
import threading
import time

import pytest

from sim2real_drivers.safety import (ACTIVE, FAULT, WAIT, CommandGuard, ConfigError, Gate, IoFault, IoGuard,
                                     require_limits, sanitize)


class Clock:
    def __init__(self):
        self.t = 10.0

    def __call__(self):
        return self.t


def test_sanitize_drops_nan_inf_and_unknown():
    acc, ign = sanitize(['a', 'b', 'c', 'x', 'd'], [1.0, float('nan'), float('inf'), 2.0, '3'], {'a', 'b', 'c', 'd'})
    assert acc == {'a': 1.0, 'd': 3.0}
    assert ign == ['b', 'c', 'x']


def test_invalid_values_do_not_update_value_or_receive_time():
    clk = Clock()
    g = CommandGuard(['v'], 0.3, clock=clk)
    g.command(['v'], [0.2])
    t0 = g.last_valid
    clk.t += 0.1
    acc, ign, _ = g.command(['v', 'zzz'], [float('nan'), 1.0])
    assert acc == [] and set(ign) == {'v', 'zzz'}
    assert g.values['v'] == 0.2 and g.last_valid == t0


def test_freshness_same_value_keeps_alive_and_expiry_gives_safe_value():
    clk = Clock()
    g = CommandGuard(['v'], 0.3, safe_value=0.0, clock=clk)
    for _ in range(20):          # 同値を 10 Hz で 2 s: 期限切れにならない
        g.command(['v'], [0.2])
        clk.t += 0.1
        assert not g.expired() and g.current()['v'] == 0.2
    clk.t += 0.31                # publisher 停止
    assert g.expired() and g.current()['v'] == 0.0
    g.command(['v'], [0.1])      # 期限後の新しい指令だけが効く
    assert g.current()['v'] == 0.1


def test_stale_stamp_is_discarded():
    clk = Clock()
    g = CommandGuard(['v'], 0.3, clock=clk)
    acc, ign, why = g.command(['v'], [0.5], stamp_age_s=0.31)
    assert acc == [] and why == 'stale stamp' and g.last_valid is None
    acc, _, _ = g.command(['v'], [0.5], stamp_age_s=0.29)
    assert acc == ['v']


def test_limits_clamp_out_of_range_command():
    g = CommandGuard(['v'], 0.3, clock=Clock(), limits={'v': (-0.5, 0.5)})
    g.command(['v'], [0.7])
    assert g.current()['v'] == 0.5


def test_gate_waits_until_enabled_and_never_resumes_from_fault():
    gate = Gate(enabled=False)
    assert not gate.on_valid_command() and gate.state == WAIT
    gate = Gate(enabled=True)
    assert gate.on_valid_command() and gate.state == ACTIVE and gate.output_allowed
    assert not gate.on_valid_command()          # 2 回目は遷移しない
    gate.fault('io')
    assert gate.state == FAULT and not gate.output_allowed
    assert not gate.on_valid_command() and gate.state == FAULT


@pytest.mark.parametrize('kwargs', [
    dict(calibrated=False),
    dict(position={'a': (-1, 1)}, max_velocity={}),
    dict(position={}, max_velocity={'a': 1.0}),
    dict(position={'a': (1, -1)}, max_velocity={'a': 1.0}),
    dict(position={'a': (-1, 1)}, max_velocity={'a': 0.0}),
    dict(position={'a': (-1, 1)}, max_velocity={'a': 1.0}, stop_rationale=False),
])
def test_require_limits_refuses(kwargs):
    kwargs.setdefault('position', {'a': (-1, 1)})
    kwargs.setdefault('max_velocity', {'a': 1.0})
    with pytest.raises(ConfigError):
        require_limits(['a'], **kwargs)


def test_require_limits_accepts_complete_config():
    require_limits(['a'], position={'a': (-1, 1)}, max_velocity={'a': 1.0})


def test_ioguard_hang_triggers_fault_action_within_100ms():
    acted = []
    guard = IoGuard(timeout_s=0.04, on_fault=lambda r: acted.append(time.monotonic()))
    started = time.monotonic()
    block = threading.Event()
    with pytest.raises(IoFault):
        guard.call(block.wait)
    assert acted and acted[0] - started < 0.1
    assert guard.fault_latency_s < 0.1
    with pytest.raises(IoFault):                # fault 後は何も通さない
        guard.call(lambda: 1)
    block.set()
    guard.close()


def test_ioguard_retries_oserror_up_to_three_then_faults():
    calls = []

    def flaky():
        calls.append(1)
        raise OSError('usb gone')
    guard = IoGuard(timeout_s=0.04, retries=3)
    with pytest.raises(IoFault):
        guard.call(flaky)
    assert len(calls) == 3 and 'failed 3 times' in guard.faulted
    guard.close()


def test_ioguard_recovers_within_retries():
    n = []

    def second_time_ok():
        n.append(1)
        if len(n) < 2:
            raise OSError('x')
        return 'ok'
    guard = IoGuard(timeout_s=0.04)
    assert guard.call(second_time_ok) == 'ok' and guard.faulted is None
    guard.close()


def test_ioguard_records_failed_fault_action():
    def cannot_send(_):
        raise OSError('disconnected')
    guard = IoGuard(timeout_s=0.04, retries=1, on_fault=cannot_send)
    with pytest.raises(IoFault):
        guard.call(lambda: (_ for _ in ()).throw(OSError('x')))
    assert 'fault action' in guard.faulted and 'disconnected' in guard.faulted
    guard.close()
