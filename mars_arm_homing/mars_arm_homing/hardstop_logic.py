"""Hardstop homing state machine for one CubeMars joint. No ROS or CAN imports.

CubeMars drivers have no homing or switch input, so the host does it:

  SEEK      Drive toward the mechanical stop with a host speed loop whose current is
            clamped to +-max_current. The torque against the stop can never exceed
            max_current, however the loop behaves.
            Stall = current saturated toward the stop AND speed ~0 for stall_time.
  MOVE      Position-speed move away from the stop by home_offset (the real zero).
  ZERO      Hold with current brake, send Set Origin (temporary), keep holding.
  VERIFY    Feedback must now read ~0, then hold position 0.

Fails (and holds with current brake) on: no feedback, a motor error code, no stop found
within max_search, overall timeout, move not finishing, overcurrent during the move,
origin not taking. All positions here are joint radians relative to the motor's frame.
"""
from dataclasses import dataclass, field
from enum import Enum

from .cubemars_can import ERROR_NAMES, Feedback


class HSState(str, Enum):
    NOT_HOMED = "NOT_HOMED"
    SEEK = "SEEK"
    MOVE = "MOVE"
    ZERO = "ZERO"
    VERIFY = "VERIFY"
    HOMED = "HOMED"
    FAILED = "FAILED"


@dataclass
class Cmd:
    kind: str            # "current" | "brake" | "pos_speed" | "set_origin"
    value: float = 0.0   # A, or rad for pos_speed
    speed: float = 0.0   # rad/s (pos_speed)
    accel: float = 0.0   # rad/s^2 (pos_speed)


@dataclass
class HardstopParams:
    direction: int = -1          # +1 / -1: which way the stop is
    seek_speed: float = 0.2      # rad/s
    max_current: float = 1.0     # A, the torque ceiling against the stop
    kp: float = 3.0              # A per rad/s
    ki: float = 10.0             # A per rad
    stall_speed: float = 0.03    # rad/s
    stall_time: float = 0.25     # s
    max_search: float = 3.5      # rad of travel before "no stop found"
    timeout: float = 30.0        # s for the whole run
    home_offset: float = 0.1     # rad from the stop to the joint zero (>= 0, away from the stop)
    move_speed: float = 0.3      # rad/s
    move_accel: float = 1.0      # rad/s^2
    move_tolerance: float = 0.02  # rad
    move_timeout: float = 10.0   # s
    move_max_current: float = 3.0  # A, above this during MOVE = blocked
    brake_current: float = 1.0   # A, holding current while zeroing / after a fault
    zero_hold_time: float = 0.2  # s held before and after Set Origin
    feedback_timeout: float = 0.2  # s


@dataclass
class HardstopHomer:
    name: str
    p: HardstopParams
    state: HSState = HSState.NOT_HOMED
    reason: str = ""
    _t0: float = 0.0
    _t_state: float = 0.0
    _start_pos: float | None = None
    _integ: float = 0.0
    _stall_since: float | None = None
    _target: float = 0.0
    _origin_sent: bool = False
    stop_position: float | None = field(default=None)
    _last_now: float | None = None

    @property
    def active(self):
        return self.state in (HSState.SEEK, HSState.MOVE, HSState.ZERO, HSState.VERIFY)

    def start(self, now):
        if self.p.direction not in (1, -1):
            raise ValueError("direction must be +1 or -1")
        if self.p.home_offset < 0:
            raise ValueError("home_offset must be >= 0 (distance away from the stop)")
        self.state, self.reason = HSState.SEEK, ""
        self._t0 = self._t_state = now
        self._start_pos = None
        self._integ = 0.0
        self._stall_since = None
        self._origin_sent = False
        self.stop_position = None
        self._last_now = now
        return [Cmd("current", 0.0)]

    def mark_not_homed(self, reason):
        self.state, self.reason = HSState.NOT_HOMED, reason

    def abort(self, reason="aborted by operator"):
        return self._fail(reason) if self.active else []

    def _fail(self, reason):
        self.state, self.reason = HSState.FAILED, reason
        return [Cmd("brake", self.p.brake_current)]

    def _enter(self, state, now):
        self.state, self._t_state = state, now

    def step(self, now, fb: Feedback | None):
        if not self.active:
            return []
        dt = max(0.0, now - (self._last_now if self._last_now is not None else now))
        self._last_now = now
        p = self.p

        if fb is None or now - fb.stamp > p.feedback_timeout:
            return self._fail("no feedback from motor (unpowered, rebooted or CAN fault)")
        if fb.error:
            return self._fail(f"motor error {fb.error}: {ERROR_NAMES.get(fb.error, '?')}")
        if now - self._t0 > p.timeout:
            return self._fail(f"homing took longer than {p.timeout:.0f} s")

        if self.state == HSState.SEEK:
            if self._start_pos is None:
                self._start_pos = fb.position
            if abs(fb.position - self._start_pos) > p.max_search:
                return self._fail(f"no hardstop within {p.max_search:.2f} rad "
                                  "(stop missing, wrong direction, or slipping)")
            err = p.direction * p.seek_speed - fb.velocity
            self._integ += err * dt
            # anti-windup: integral alone can never ask for more than max_current
            lim = p.max_current / p.ki if p.ki > 0 else 0.0
            self._integ = max(-lim, min(lim, self._integ))
            amps = max(-p.max_current, min(p.max_current, p.kp * err + p.ki * self._integ))
            pushing = p.direction * amps >= 0.9 * p.max_current
            if pushing and abs(fb.velocity) < p.stall_speed:
                if self._stall_since is None:
                    self._stall_since = now
                elif now - self._stall_since >= p.stall_time:
                    self.stop_position = fb.position
                    self._target = fb.position - p.direction * p.home_offset
                    self._enter(HSState.MOVE, now)
                    return [Cmd("pos_speed", self._target, p.move_speed, p.move_accel)]
            else:
                self._stall_since = None
            return [Cmd("current", amps)]

        if self.state == HSState.MOVE:
            if abs(fb.current) > p.move_max_current:
                return self._fail(f"current {fb.current:.2f} A moving off the stop (blocked?)")
            if now - self._t_state > p.move_timeout:
                return self._fail("did not reach the zero position after the stop")
            if abs(fb.position - self._target) < p.move_tolerance and abs(fb.velocity) < p.stall_speed:
                self._enter(HSState.ZERO, now)
                return [Cmd("brake", p.brake_current)]
            return [Cmd("pos_speed", self._target, p.move_speed, p.move_accel)]

        if self.state == HSState.ZERO:
            held = now - self._t_state
            if not self._origin_sent and held >= p.zero_hold_time:
                self._origin_sent = True
                self._t_state = now
                return [Cmd("brake", p.brake_current), Cmd("set_origin")]
            if self._origin_sent and held >= p.zero_hold_time:
                self._enter(HSState.VERIFY, now)
            return [Cmd("brake", p.brake_current)]

        # VERIFY
        if abs(fb.position) < p.move_tolerance:
            self.state, self.reason = HSState.HOMED, ""
            return [Cmd("pos_speed", 0.0, p.move_speed, p.move_accel)]
        if now - self._t_state > 0.5:
            return self._fail(f"origin did not take (reads {fb.position:.3f} rad, expected 0)")
        return [Cmd("brake", p.brake_current)]


def watch_homed(homer: HardstopHomer, now, fb: Feedback | None, timeout):
    """A CubeMars temporary origin is lost when the motor loses power, so lost feedback
    un-homes the joint. Returns True if it was un-homed."""
    if homer.state != HSState.HOMED:
        return False
    if fb is None or now - fb.stamp > timeout:
        homer.mark_not_homed("feedback lost after homing; motor may have lost power (origin lost)")
        return True
    return False
