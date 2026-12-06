from mars_arm_homing.homing_logic import (Action, HomingLimits, JointHomer, JointState,
                                          watch_homed)
from mars_arm_homing.odrive_can import Heartbeat

IDLE, HOMING, CLOSED = 1, 11, 8
SUCCESS, BUSY, CANCELLED, NO_ENDSTOP = 0, 1, 2, 12


def hb(t, state, result=SUCCESS, err=0):
    return Heartbeat(err, state, result, False, t)


def homer(timeout=10.0):
    return JointHomer("j", HomingLimits(timeout=timeout, start_timeout=1.0, heartbeat_timeout=0.5))


def test_happy_path():
    h = homer()
    assert h.start(0.0) == Action.SEND_HOMING
    # stale SUCCESS from before the request must not count
    assert h.step(0.05, hb(-0.01, IDLE, SUCCESS)) == Action.NONE and h.state == JointState.REQUESTED
    h.step(0.1, hb(0.1, HOMING, BUSY))
    assert h.state == JointState.HOMING
    h.step(3.0, hb(3.0, HOMING, BUSY))
    assert h.step(3.1, hb(3.1, IDLE, SUCCESS)) == Action.NONE
    assert h.state == JointState.HOMED


def test_missed_switch_times_out_and_stops_motor():
    h = homer(timeout=5.0)
    h.start(0.0)
    h.step(0.1, hb(0.1, HOMING, BUSY))
    assert h.step(5.2, hb(5.2, HOMING, BUSY)) == Action.SEND_IDLE
    assert h.state == JointState.FAILED and "not reached" in h.reason


def test_refused_homing_without_endstop():
    h = homer()
    h.start(0.0)
    assert h.step(0.5, hb(0.5, IDLE, NO_ENDSTOP)) == Action.NONE
    assert h.step(1.2, hb(1.2, IDLE, NO_ENDSTOP)) == Action.SEND_IDLE
    assert h.state == JointState.FAILED and "HOMING_WITHOUT_ENDSTOP" in h.reason


def test_axis_error_fails():
    h = homer()
    h.start(0.0)
    h.step(0.1, hb(0.1, HOMING, BUSY))
    assert h.step(0.2, hb(0.2, IDLE, BUSY, err=0x4000000)) == Action.SEND_IDLE
    assert h.state == JointState.FAILED


def test_heartbeat_lost_fails():
    h = homer()
    h.start(0.0)
    h.step(0.1, hb(0.1, HOMING, BUSY))
    assert h.step(1.0, hb(0.1, HOMING, BUSY)) == Action.SEND_IDLE
    assert "heartbeat" in h.reason
    h2 = homer()
    h2.start(0.0)
    assert h2.step(0.1, None) == Action.SEND_IDLE


def test_cancelled_homing_fails_without_extra_idle():
    h = homer()
    h.start(0.0)
    h.step(0.1, hb(0.1, HOMING, BUSY))
    assert h.step(0.2, hb(0.2, IDLE, CANCELLED)) == Action.NONE
    assert h.state == JointState.FAILED and "CANCELLED" in h.reason


def test_abort():
    h = homer()
    h.start(0.0)
    assert h.abort() == Action.SEND_IDLE and h.state == JointState.FAILED
    assert homer().abort() == Action.NONE


def test_watch_homed_unhomes_on_lost_heartbeat():
    h = homer()
    h.start(0.0)
    h.step(0.1, hb(0.1, HOMING, BUSY))
    h.step(0.2, hb(0.2, IDLE, SUCCESS))
    assert not watch_homed(h, 0.3, hb(0.25, CLOSED), 0.5)
    assert watch_homed(h, 2.0, hb(0.25, CLOSED), 0.5)
    assert h.state == JointState.NOT_HOMED
