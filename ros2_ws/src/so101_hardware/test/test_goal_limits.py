"""R-06(b) の判定対象は、毎回バスへ書く整数目標。"""
import math
from dataclasses import replace
from unittest.mock import Mock, call

import pytest

from helpers import IDS, joints, make_bus
from so101_hardware.calibration import RAD_PER_TICK as K
from so101_hardware.driver import ArmDriver, IoStallError


def started(**kw):
    bus, mock, clock = make_bus()
    clock.t = 0.0
    d = ArmDriver(bus, joints(), clock=clock, **kw)
    d.start()
    d.command(['shoulder_pan'], [1.0])
    return d, mock, clock


def test_partial_command_only_writes_current_ticks_before_enable():
    d, mock, clock = started()
    mock.servos[2].pos = 1100
    calls = Mock()
    d.bus.write_goals = calls.write
    d.bus.set_torque = calls.torque
    d.step()
    raw = dict.fromkeys(IDS, 2048)
    raw[2] = 1100
    assert calls.mock_calls == [call.write(raw), call.torque(IDS, True)]
    clock.advance(0.02)
    d.step()
    calls.write.assert_called_with({**raw, 1: 2074})


@pytest.mark.parametrize('v', [0.01, 0.05, math.nextafter(K / .02, 0)])
def test_no_progress_rejected(v):
    with pytest.raises(ValueError, match='less than 1 tick'):
        started(max_velocity_rad_s=v)


@pytest.mark.parametrize('v', [K / .02, math.nextafter(K / .02, math.inf)])
def test_one_tick_is_possible(v):
    d, mock, clock = started(max_velocity_rad_s=v)
    d.step()
    clock.advance(.02)
    d.step()
    assert mock.goal_ticks(1) == 2049


def test_write_start_spacing_counts_same_value_writes_and_read_jitter():
    d, mock, clock = started(max_velocity_rad_s=.5)
    mock.latency_s = .018
    d.step()
    mock.latency_s = 0
    for t, expected in [(.020, 2048), (.020, 2048), (.022, 2048),
                        (.042, 2054), (.342, 2119)]:
        clock.t = t
        d.step()
        assert mock.goal_ticks(1) == expected
    d.command(['shoulder_pan'], [-1.0])
    clock.advance(.01)
    d.step()
    assert mock.goal_ticks(1) == 2116


@pytest.mark.parametrize('direction', [1, -1])
def test_both_ends_and_reversal_on_every_joint(direction):
    js = [replace(j, direction=direction) for j in joints()]
    bus, mock, clock = make_bus()
    d = ArmDriver(bus, js, clock=clock, max_velocity_rad_s=.5)
    d.start()
    prev = dict.fromkeys(IDS, 2048)
    for sign in (1, -1):
        for _ in range(650):
            d.command([j.name for j in js],
                      [j.max_rad + .2 if sign > 0 else j.min_rad - .2 for j in js])
            d.step()
            for j in js:
                q = mock.goal_ticks(j.servo_id)
                assert j.min_rad <= j.to_rad(q) <= j.max_rad
                assert abs(q - prev[j.servo_id]) <= 6
                prev[j.servo_id] = q
            clock.advance(.02)
        for j in js:
            adjacent = j.to_rad(prev[j.servo_id] + direction * sign)
            assert not j.min_rad <= adjacent <= j.max_rad


def test_register_intersection_and_empty_range():
    j = replace(joints()[0], offset_ticks=10, direction=-1, min_rad=-8., max_rad=2.)
    assert j.tick_bounds == (0, 4095)
    for a, b in [(.1, .9), (11, 12)]:
        with pytest.raises(ValueError, match='no integer tick'):
            ArmDriver(None, [replace(j, min_rad=a * K, max_rad=b * K)])


@pytest.mark.parametrize('base, pan', [(3299, 3300), (2048, 2055), (2048, None), (2048, 2054)])
def test_timeout_requires_fresh_exact_hold_or_latches(base, pan):
    d, mock, clock = started(max_velocity_rad_s=.5)
    mock.servos[1].pos = base
    d.command(['shoulder_pan'], [(base - 2048) * K])
    d.step()
    clock.t = .5
    d.step()
    assert not d.holding
    read = d.bus.read_states
    states = read(IDS)
    if pan is None:
        del states[1]
    else:
        states[1] = replace(states[1], position=pan)
    d.bus.read_states = lambda ids: states
    d.bus.write_goals = Mock(wraps=d.bus.write_goals)
    clock.t = .52
    d.step()
    d.bus.read_states = read
    if pan == 2054:
        assert d.holding and mock.goal_ticks(1) == pan and not d.hold_fault
        d.command(['shoulder_pan'], [-1.])
        clock.advance(.02)
        d.step()
        assert not d.holding and mock.goal_ticks(1) == 2048
    else:
        assert d.hold_fault and not d.holding
        assert not d.command(['shoulder_pan'], [-1.])[0]
        clock.advance(.02)
        d.step()
        d.bus.write_goals.assert_not_called()


@pytest.mark.parametrize('first', [True, False])
def test_uncertain_write_faults_without_restart(first):
    d, mock, clock = started()
    if not first:
        d.step()
        clock.advance(.02)
    previous = d.goal.copy()
    d.bus.write_goals = Mock(side_effect=OSError('lost write'))
    for _ in range(2):
        with pytest.raises(IoStallError, match='lost write'):
            d.step()
        assert not mock.torque(1) and d.goal == previous
        assert not d.command(['shoulder_pan'], [.1])[0]
    d.bus.write_goals.assert_called_once()


def test_expired_command_cannot_enable_after_missing_measurement():
    d, mock, clock = started()
    mock.missing.add(2)
    d.step()
    clock.advance(.5)
    mock.missing.clear()
    d.step()
    assert not d.torque_on and not d.target and not d.holding


def test_rounded_product_does_not_allow_an_extra_tick():
    dt = .00005
    v = math.nextafter(3 * K / dt, 0.)
    d, mock, clock = started(max_velocity_rad_s=v)
    d.step()
    clock.advance(dt)
    d.step()
    assert mock.goal_ticks(1) == 2050
