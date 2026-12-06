import math

from mars_arm_homing.cubemars_can import Feedback
from mars_arm_homing.hardstop_logic import HardstopHomer, HardstopParams, HSState, watch_homed

DT = 0.02


class SimJoint:
    """Crude wrist: torque = k*current, viscous friction, optional gravity, a rigid stop."""

    def __init__(self, pos=0.0, stop=-1.0, gravity=0.0, has_stop=True):
        self.pos, self.vel, self.stop, self.gravity, self.has_stop = pos, 0.0, stop, gravity, has_stop
        self.origin = 0.0
        self.max_push_current = 0.0
        self.mode, self.cmd = ("current", 0.0)

    def apply(self, cmds):
        for c in cmds:
            if c.kind == "set_origin":
                self.origin = self.pos
            else:
                self.mode, self.cmd = c.kind, c
        return self

    def tick(self):
        cur = 0.0
        if self.mode == "current":
            cur = self.cmd.value
            acc = 40.0 * cur - 8.0 * self.vel + self.gravity
            self.vel += acc * DT
        elif self.mode == "brake":
            self.vel = 0.0
            cur = 0.3
        elif self.mode == "pos_speed":
            tgt = self.cmd.value + self.origin
            step = max(-self.cmd.speed * DT, min(self.cmd.speed * DT, tgt - self.pos))
            self.vel = step / DT
            cur = 0.5
        self.pos += self.vel * DT
        if self.has_stop and self.pos <= self.stop:
            self.pos, self.vel = self.stop, 0.0
            if self.mode == "current":
                self.max_push_current = max(self.max_push_current, abs(cur))
        self.current = cur

    def fb(self, t):
        return Feedback(self.pos - self.origin, self.vel, self.current, 30, 0, t)


def run(joint, params, steps=3000):
    h = HardstopHomer("wrist", params)
    t = 0.0
    joint.apply(h.start(t))
    for _ in range(steps):
        joint.tick()
        t += DT
        joint.apply(h.step(t, joint.fb(t)))
        if not h.active:
            break
    return h, joint


def test_homes_against_stop_with_offset():
    p = HardstopParams(direction=-1, max_current=1.0, home_offset=0.2)
    h, j = run(SimJoint(pos=0.5, stop=-1.0), p)
    assert h.state == HSState.HOMED, h.reason
    assert math.isclose(h.stop_position, -1.0, abs_tol=0.01)
    assert math.isclose(j.origin, -0.8, abs_tol=0.03)   # zero = stop + offset
    assert j.max_push_current <= p.max_current + 1e-9  # torque into the stop never above the cap


def test_homes_with_gravity_pulling_toward_stop():
    p = HardstopParams(direction=-1, max_current=1.0, home_offset=0.2)
    h, j = run(SimJoint(pos=0.5, stop=-1.0, gravity=-15.0), p)
    assert h.state == HSState.HOMED, h.reason
    assert j.max_push_current <= p.max_current + 1e-9


def test_already_at_stop():
    h, _ = run(SimJoint(pos=-1.0, stop=-1.0), HardstopParams(direction=-1))
    assert h.state == HSState.HOMED, h.reason


def test_positive_direction():
    # stop on the + side: mirror the simulated joint
    p = HardstopParams(direction=1, home_offset=0.1)
    j = SimJoint(pos=0.0, stop=-1.0)
    h = HardstopHomer("w", p)
    t = 0.0
    cmds = h.start(t)
    for _ in range(3000):
        # mirror: the joint sees -commands, reports -feedback
        mirrored = []
        for c in cmds:
            c2 = type(c)(c.kind, -c.value if c.kind in ("current", "pos_speed") else c.value, c.speed, c.accel)
            mirrored.append(c2)
        j.apply(mirrored)
        j.tick()
        t += DT
        f = j.fb(t)
        cmds = h.step(t, Feedback(-f.position, -f.velocity, -f.current, 30, 0, t))
        if not h.active:
            break
    assert h.state == HSState.HOMED, h.reason
    assert math.isclose(h.stop_position, 1.0, abs_tol=0.01)


def test_missing_stop_fails_within_search_distance():
    p = HardstopParams(direction=-1, max_search=1.0)
    h, j = run(SimJoint(pos=0.0, has_stop=False), p)
    assert h.state == HSState.FAILED and "no hardstop" in h.reason
    assert abs(j.pos) < 1.0 + 0.05


def test_feedback_lost_fails():
    p = HardstopParams()
    h = HardstopHomer("w", p)
    h.start(0.0)
    cmds = h.step(0.5, Feedback(0, 0, 0, 30, 0, 0.0))
    assert h.state == HSState.FAILED and cmds[0].kind == "brake"


def test_motor_error_fails():
    h = HardstopHomer("w", HardstopParams())
    h.start(0.0)
    h.step(0.02, Feedback(0, 0, 0, 30, 2, 0.02))
    assert h.state == HSState.FAILED and "over-current" in h.reason


def test_timeout():
    p = HardstopParams(timeout=1.0, max_search=100)
    h, _ = run(SimJoint(pos=0.0, has_stop=False), p)
    assert h.state == HSState.FAILED


def test_watch_homed():
    h, _ = run(SimJoint(pos=0.5, stop=-1.0), HardstopParams())
    assert h.state == HSState.HOMED
    assert not watch_homed(h, 100.0, Feedback(0, 0, 0, 30, 0, 99.95), 0.2)
    assert watch_homed(h, 100.0, Feedback(0, 0, 0, 30, 0, 99.0), 0.2)
    assert h.state == HSState.NOT_HOMED
