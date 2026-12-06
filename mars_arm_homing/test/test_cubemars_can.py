import math
import struct
import time

import can

from mars_arm_homing import cubemars_can as cm


def test_ids():
    assert cm.frame_id(cm.MODE_SET_ORIGIN, 30) == 0x51E
    assert cm.feedback_id(30) == 0x291E


def test_conversion_roundtrip():
    c = cm.Conversion(gear_ratio=36, pole_pairs=14)
    assert math.isclose(c.erpm_to_rad_s(c.rad_s_to_erpm(0.7)), 0.7)
    assert math.isclose(c.rad_s_to_erpm(2 * math.pi / 60), 36 * 14)  # 1 output rpm


def test_decode_feedback():
    c = cm.Conversion(36, 14)
    data = struct.pack(">hhhbB", 900, -50, 125, 31, 0)  # 90.0 deg, -500 ERPM, 1.25 A
    fb = cm.decode_feedback(data, c, 1.0)
    assert math.isclose(fb.position, math.pi / 2)
    assert math.isclose(fb.velocity, c.erpm_to_rad_s(-500))
    assert math.isclose(fb.current, 1.25) and fb.temperature == 31


def test_encoders():
    assert cm.encode_current(5.0) == bytes.fromhex("00001388")
    assert cm.encode_current(-1.0) == struct.pack(">i", -1000)
    assert cm.encode_set_origin() == b"\x00"
    pos, spd, acc = struct.unpack(">ihh", cm.encode_position_speed(-90.0, 5000, 20000))
    assert (pos, spd, acc) == (-900000, 500, 2000)


def test_bus_roundtrip():
    host = can.Bus(interface="virtual", channel="cm1")
    motor = can.Bus(interface="virtual", channel="cm1")
    b = cm.CubeMarsBus({30: cm.Conversion(36, 14)}, bus=host)
    try:
        motor.send(can.Message(arbitration_id=0x291E, data=struct.pack(">hhhbB", 100, 0, 0, 25, 0),
                               is_extended_id=True))
        motor.send(can.Message(arbitration_id=0x41, data=bytes(8), is_extended_id=False))  # ODrive frame, ignored
        for _ in range(100):
            if b.feedback(30):
                break
            time.sleep(0.01)
        assert math.isclose(b.feedback(30).position, math.radians(10.0))
        b.set_origin(30)
        m = motor.recv(1.0)
        while m is not None and m.arbitration_id != 0x51E:
            m = motor.recv(1.0)
        assert m is not None and m.is_extended_id and bytes(m.data) == b"\x00"
    finally:
        b.shutdown()
        motor.shutdown()
