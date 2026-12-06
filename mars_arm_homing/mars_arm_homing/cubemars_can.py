"""CubeMars AK servo-mode CAN messages used for hardstop homing. No ROS imports.

Frames are extended (29-bit): ID = (mode << 8) | can_id, payloads big-endian.
Reference: CubeMars AK Series Module Driver Manual v1.0.17, section 5.1
https://www.cubemars.com/images/file/20250522/1747899365958473.pdf

Units on this side of the API are JOINT units (rad, rad/s, A). Conversion:
  * speed: ERPM = joint rad/s * gear_ratio * pole_pairs * 60 / (2*pi)
  * position: the manual does not say if servo-mode degrees are output-shaft or rotor
    degrees, so `position_scale` = feedback degrees per joint degree (1.0 = output shaft,
    gear_ratio = rotor). Check it on the bench (README).
"""
import math
import struct
import threading
import time
from dataclasses import dataclass

MODE_DUTY = 0
MODE_CURRENT = 1
MODE_CURRENT_BRAKE = 2
MODE_RPM = 3
MODE_POSITION = 4
MODE_SET_ORIGIN = 5
MODE_POSITION_SPEED = 6
FEEDBACK_FUNCTION_ID = 0x29

ERROR_NAMES = {0: "none", 1: "motor over-temperature", 2: "over-current", 3: "over-voltage",
               4: "under-voltage", 5: "encoder fault", 6: "MOSFET over-temperature",
               7: "motor stall"}


def frame_id(mode: int, can_id: int) -> int:
    if not 0 <= can_id <= 0xFF:
        raise ValueError(f"CubeMars can_id must be 0..255, got {can_id}")
    return (mode << 8) | can_id


def feedback_id(can_id: int) -> int:
    return frame_id(FEEDBACK_FUNCTION_ID, can_id)


@dataclass
class Conversion:
    gear_ratio: float
    pole_pairs: int
    position_scale: float = 1.0  # feedback degrees per joint degree

    def rad_s_to_erpm(self, v):
        return v * self.gear_ratio * self.pole_pairs * 60.0 / (2.0 * math.pi)

    def erpm_to_rad_s(self, erpm):
        return erpm * 2.0 * math.pi / (60.0 * self.gear_ratio * self.pole_pairs)

    def rad_to_deg(self, rad):
        return math.degrees(rad) * self.position_scale

    def deg_to_rad(self, deg):
        return math.radians(deg / self.position_scale)


@dataclass
class Feedback:
    position: float   # joint rad
    velocity: float   # joint rad/s
    current: float    # A (motor current, signed)
    temperature: int  # C
    error: int
    stamp: float      # time.monotonic()

    @property
    def error_name(self):
        return ERROR_NAMES.get(self.error, str(self.error))


def decode_feedback(data: bytes, conv: Conversion, stamp: float) -> Feedback:
    if len(data) < 8:
        raise ValueError(f"feedback needs 8 bytes, got {len(data)}")
    pos, spd, cur, temp, err = struct.unpack(">hhhbB", bytes(data[:8]))
    return Feedback(position=conv.deg_to_rad(pos * 0.1),
                    velocity=conv.erpm_to_rad_s(spd * 10.0),
                    current=cur * 0.01, temperature=temp, error=err, stamp=stamp)


def _clamp(v, lo, hi):
    return max(lo, min(hi, v))


def encode_current(amps: float) -> bytes:
    return struct.pack(">i", int(round(_clamp(amps, -60.0, 60.0) * 1000.0)))


def encode_brake(amps: float) -> bytes:
    return struct.pack(">i", int(round(_clamp(abs(amps), 0.0, 60.0) * 1000.0)))


def encode_position_speed(deg: float, erpm: float, erpm_per_s: float) -> bytes:
    return struct.pack(">ihh",
                       int(round(_clamp(deg, -36000.0, 36000.0) * 10000.0)),
                       int(round(_clamp(abs(erpm) / 10.0, 0, 32767))),
                       int(round(_clamp(abs(erpm_per_s) / 10.0, 0, 32767))))


def encode_set_origin(permanent: bool = False) -> bytes:
    return bytes([1 if permanent else 0])


class CubeMarsBus:
    """Tracks servo-mode feedback and sends servo-mode commands on a python-can bus.

    Opens its own SocketCAN socket. Only extended feedback frames of the given IDs are read.
    """

    def __init__(self, conversions: dict, channel="can0", interface="socketcan", bus=None):
        import can

        self._can = can
        self.conv = dict(conversions)  # can_id -> Conversion
        self._by_fb_id = {feedback_id(cid): cid for cid in self.conv}
        if bus is None:
            filters = [{"can_id": fid, "can_mask": 0x1FFFFFFF, "extended": True}
                       for fid in self._by_fb_id]
            bus = can.Bus(channel=channel, interface=interface, can_filters=filters)
        self.bus = bus
        self._lock = threading.Lock()
        self._fb = {}
        self._notifier = can.Notifier(self.bus, [self._on_message])

    def _on_message(self, msg):
        if not msg.is_extended_id:
            return
        cid = self._by_fb_id.get(msg.arbitration_id)
        if cid is None:
            return
        try:
            fb = decode_feedback(msg.data, self.conv[cid], time.monotonic())
        except ValueError:
            return
        with self._lock:
            self._fb[cid] = fb

    def feedback(self, can_id):
        with self._lock:
            return self._fb.get(can_id)

    def _send(self, mode, can_id, data):
        self.bus.send(self._can.Message(arbitration_id=frame_id(mode, can_id), data=data,
                                        is_extended_id=True))

    def send_current(self, can_id, amps):
        self._send(MODE_CURRENT, can_id, encode_current(amps))

    def send_brake(self, can_id, amps):
        self._send(MODE_CURRENT_BRAKE, can_id, encode_brake(amps))

    def send_position_speed(self, can_id, rad, rad_s, rad_s2):
        c = self.conv[can_id]
        self._send(MODE_POSITION_SPEED, can_id,
                   encode_position_speed(c.rad_to_deg(rad), c.rad_s_to_erpm(rad_s),
                                         c.rad_s_to_erpm(rad_s2)))

    def set_origin(self, can_id, permanent=False):
        self._send(MODE_SET_ORIGIN, can_id, encode_set_origin(permanent))

    def shutdown(self):
        self._notifier.stop()
        self.bus.shutdown()
