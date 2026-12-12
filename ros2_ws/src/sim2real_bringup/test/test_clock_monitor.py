import pytest

from sim2real_bringup.clock_guard import BACKWARD, OK, STALLED, ClockMonitor


def feed(mon, series, start_mono=100.0, rate=100.0):
    r, mono = OK, start_mono
    for k, t in enumerate(series):
        mono = start_mono + k / rate
        r = mon.on_clock(t, mono)
        if r != OK:
            return r, mono
    return r, mono


def test_known_clock_series_0_to_10s_at_100hz_is_ok():
    mon = ClockMonitor(100.0)
    r, mono = feed(mon, [k / 100.0 for k in range(1001)])
    assert r == OK and mon.poll(mono) == OK and mon.last_sim == pytest.approx(10.0)


def test_no_clock_for_5s_is_stalled():
    mon = ClockMonitor(100.0)
    assert mon.poll(104.9) == OK
    assert mon.poll(105.1) == STALLED


def test_clock_stops_for_5s_is_stalled_but_4s_pause_resumes():
    mon = ClockMonitor(100.0)
    mon.on_clock(1.0, 100.0)
    assert mon.poll(104.0) == OK
    assert mon.on_clock(1.0, 104.0) == OK           # 同じ値の再送は「進んだ」に数えない
    assert mon.poll(104.9) == OK
    assert mon.on_clock(1.01, 104.95) == OK         # 5 s 未満の停止→再開は継続
    assert mon.poll(109.0) == OK
    assert mon.poll(110.0) == STALLED


def test_backward_clock_is_detected():
    mon = ClockMonitor(100.0)
    mon.on_clock(5.0, 100.0)
    assert mon.on_clock(4.99, 100.01) == BACKWARD
