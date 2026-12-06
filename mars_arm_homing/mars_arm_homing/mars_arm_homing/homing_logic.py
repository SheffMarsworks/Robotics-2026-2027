"""Homing state machine for one ODrive joint. No ROS or CAN imports, so it is unit-testable.

The ODrive does the actual homing (drive to min_endstop, set pos_estimate to the endstop
offset, move to zero, go IDLE). This class decides, from the heartbeats, whether that
worked, and enforces the host-side safety limits the ODrive does not have:

  * a total timeout, so a missed or broken switch cannot let the joint run forever
  * a heartbeat watchdog, so a lost ODrive (reboot, cable) is a failure, not a hang
  * any axis error is a failure

Feed it with step(now, heartbeat) and act on the returned Action.
"""
from dataclasses import dataclass
from enum import Enum

from .odrive_can import (AXIS_STATE_HOMING, AXIS_STATE_IDLE, PROCEDURE_SUCCESS,
                         PROCEDURE_RESULT_NAMES, Heartbeat)


class JointState(str, Enum):
    NOT_HOMED = "NOT_HOMED"
    REQUESTED = "REQUESTED"      # HOMING sent, waiting for the ODrive to report it
    HOMING = "HOMING"            # ODrive reports HOMING
    HOMED = "HOMED"
    FAILED = "FAILED"


class Action(str, Enum):
    NONE = "NONE"
    SEND_HOMING = "SEND_HOMING"
    SEND_IDLE = "SEND_IDLE"      # stop the motor (it will be unpowered: mind gravity)


@dataclass
class HomingLimits:
    timeout: float = 30.0            # s, whole homing run, including the move to zero
    start_timeout: float = 1.0       # s, ODrive must enter HOMING within this
    heartbeat_timeout: float = 0.5   # s, heartbeat older than this = ODrive lost


class JointHomer:
    def __init__(self, name: str, limits: HomingLimits):
        self.name = name
        self.limits = limits
        self.state = JointState.NOT_HOMED
        self.reason = ""
        self._t0 = None

    def start(self, now: float) -> Action:
        self.state = JointState.REQUESTED
        self.reason = ""
        self._t0 = now
        return Action.SEND_HOMING

    def abort(self, reason="aborted by operator") -> Action:
        if self.state in (JointState.REQUESTED, JointState.HOMING):
            return self._fail(reason)
        return Action.NONE

    def mark_not_homed(self, reason: str):
        self.state = JointState.NOT_HOMED
        self.reason = reason

    @property
    def active(self) -> bool:
        return self.state in (JointState.REQUESTED, JointState.HOMING)

    def _fail(self, reason: str) -> Action:
        self.state = JointState.FAILED
        self.reason = reason
        return Action.SEND_IDLE

    def step(self, now: float, hb: Heartbeat | None) -> Action:
        if not self.active:
            return Action.NONE

        elapsed = now - self._t0
        if hb is None or now - hb.stamp > self.limits.heartbeat_timeout:
            return self._fail("no heartbeat from ODrive (rebooted, unpowered or CAN fault)")
        if hb.axis_error:
            return self._fail(f"ODrive axis error 0x{hb.axis_error:08X} "
                              f"(result {PROCEDURE_RESULT_NAMES.get(hb.procedure_result, hb.procedure_result)})")
        if elapsed > self.limits.timeout:
            return self._fail(f"switch not reached within {self.limits.timeout:.0f} s "
                              "(missed or broken switch, or blocked joint)")

        if self.state == JointState.REQUESTED:
            # Ignore heartbeats from before we asked: their procedure_result is stale.
            if hb.stamp < self._t0:
                return Action.NONE
            if hb.axis_state == AXIS_STATE_HOMING:
                self.state = JointState.HOMING
                return Action.NONE
            if elapsed > self.limits.start_timeout:
                result = PROCEDURE_RESULT_NAMES.get(hb.procedure_result, hb.procedure_result)
                return self._fail(f"ODrive refused HOMING (state {hb.state_name}, result {result}); "
                                  "check min_endstop is enabled and the axis is calibrated")
            return Action.NONE

        # HOMING: wait for the ODrive to leave HOMING, then judge the result.
        if hb.axis_state == AXIS_STATE_HOMING:
            return Action.NONE
        if hb.procedure_result == PROCEDURE_SUCCESS:
            self.state = JointState.HOMED
            self.reason = ""
            return Action.NONE
        result = PROCEDURE_RESULT_NAMES.get(hb.procedure_result, hb.procedure_result)
        reason = f"homing ended with {result}"
        action = self._fail(reason)
        # Already out of HOMING; only force IDLE if it is not idle already.
        return action if hb.axis_state != AXIS_STATE_IDLE else Action.NONE


def watch_homed(homer: JointHomer, now: float, hb: Heartbeat | None, heartbeat_timeout: float):
    """For a HOMED joint: a lost heartbeat means the ODrive may have rebooted and lost
    its position, so the joint is no longer homed. Returns True if it was un-homed."""
    if homer.state != JointState.HOMED:
        return False
    if hb is None or now - hb.stamp > heartbeat_timeout:
        homer.mark_not_homed("heartbeat lost after homing; ODrive may have rebooted")
        return True
    return False
