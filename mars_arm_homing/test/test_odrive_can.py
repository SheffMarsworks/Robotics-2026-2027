import struct
import time

import can
import pytest

from mars_arm_homing import odrive_can as oc


def test_arbitration_id():
    assert oc.arbitration_id(1, oc.CMD_SET_AXIS_STATE) == 0x27
    assert oc.arbitration_id(2, oc.CMD_HEARTBEAT) == 0x41
    assert oc.split_arbitration_id(0x41) == (2, oc.CMD_HEARTBEAT)
    with pytest.raises(ValueError):
        oc.arbitration_id(64, 1)


def test_heartbeat_decode():
    data = struct.pack("<IBBBB", 0x10, oc.AXIS_STATE_HOMING, oc.PROCEDURE_BUSY, 0, 0)
    hb = oc.decode_heartbeat(data, 1.0)
    assert hb.axis_error == 0x10 and hb.state_name == "HOMING" and hb.result_name == "BUSY"


def test_set_axis_state_payload():
    assert oc.encode_set_axis_state(11) == b"\x0b\x00\x00\x00"


def test_bus_tracks_heartbeat_and_sends_state():
    host = can.Bus(interface="virtual", channel="t1", receive_own_messages=False)
    odrive = can.Bus(interface="virtual", channel="t1")
    bus = oc.ODriveBus([1], bus=host)
    try:
        odrive.send(can.Message(arbitration_id=oc.arbitration_id(1, oc.CMD_HEARTBEAT),
                                data=struct.pack("<IBBBB", 0, 1, 0, 1, 0), is_extended_id=False))
        # An extended-ID (CubeMars-style) frame must be ignored
        odrive.send(can.Message(arbitration_id=0x0000051E, data=b"\x00", is_extended_id=True))
        for _ in range(100):
            if bus.heartbeat(1):
                break
            time.sleep(0.01)
        assert bus.heartbeat(1).axis_state == oc.AXIS_STATE_IDLE
        bus.set_axis_state(1, oc.AXIS_STATE_HOMING)
        msg = odrive.recv(timeout=1.0)
        while msg is not None and msg.arbitration_id != 0x27:
            msg = odrive.recv(timeout=1.0)
        assert msg is not None and bytes(msg.data) == b"\x0b\x00\x00\x00"
    finally:
        bus.shutdown()
        odrive.shutdown()
