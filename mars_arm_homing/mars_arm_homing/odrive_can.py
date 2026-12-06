"""ODrive CANSimple messages used for homing (firmware 0.6.x: S1, Pro, Micro).

No ROS imports here, so this file can be tested on its own.

Frame ID = (node_id << 5) | cmd_id, standard 11-bit frames, little-endian payloads.
Reference: https://docs.odriverobotics.com/v/latest/manual/can-protocol.html
"""
import struct
import threading
import time
from dataclasses import dataclass

# Command IDs
CMD_HEARTBEAT = 0x01
CMD_ESTOP = 0x02
CMD_RXSDO = 0x04
CMD_TXSDO = 0x05
CMD_SET_AXIS_STATE = 0x07
CMD_CLEAR_ERRORS = 0x18

# AxisState values
AXIS_STATE_UNDEFINED = 0
AXIS_STATE_IDLE = 1
AXIS_STATE_CLOSED_LOOP_CONTROL = 8
AXIS_STATE_HOMING = 11

AXIS_STATE_NAMES = {
    0: "UNDEFINED", 1: "IDLE", 2: "STARTUP_SEQUENCE", 3: "FULL_CALIBRATION_SEQUENCE",
    4: "MOTOR_CALIBRATION", 6: "ENCODER_INDEX_SEARCH", 7: "ENCODER_OFFSET_CALIBRATION",
    8: "CLOSED_LOOP_CONTROL", 9: "LOCKIN_SPIN", 10: "ENCODER_DIR_FIND", 11: "HOMING",
    12: "ENCODER_HALL_POLARITY_CALIBRATION", 13: "ENCODER_HALL_PHASE_CALIBRATION",
    14: "ANTICOGGING_CALIBRATION",
}

# ProcedureResult values (heartbeat byte 5)
PROCEDURE_SUCCESS = 0
PROCEDURE_BUSY = 1

PROCEDURE_RESULT_NAMES = {
    0: "SUCCESS", 1: "BUSY", 2: "CANCELLED", 3: "DISARMED", 4: "NO_RESPONSE",
    5: "POLE_PAIR_CPR_MISMATCH", 6: "PHASE_RESISTANCE_OUT_OF_RANGE",
    7: "PHASE_INDUCTANCE_OUT_OF_RANGE", 8: "UNBALANCED_PHASES", 9: "INVALID_MOTOR_TYPE",
    10: "ILLEGAL_HALL_STATE", 11: "TIMEOUT", 12: "HOMING_WITHOUT_ENDSTOP",
    13: "INVALID_STATE", 14: "NOT_CALIBRATED", 15: "NOT_CONVERGING",
}


def arbitration_id(node_id: int, cmd_id: int) -> int:
    if not 0 <= node_id <= 0x3F:
        raise ValueError(f"ODrive node_id must be 0..63, got {node_id}")
    return (node_id << 5) | cmd_id


def split_arbitration_id(arb_id: int):
    return arb_id >> 5, arb_id & 0x1F


@dataclass
class Heartbeat:
    axis_error: int
    axis_state: int
    procedure_result: int
    trajectory_done: bool
    stamp: float  # time.monotonic() when received

    @property
    def state_name(self) -> str:
        return AXIS_STATE_NAMES.get(self.axis_state, str(self.axis_state))

    @property
    def result_name(self) -> str:
        return PROCEDURE_RESULT_NAMES.get(self.procedure_result, str(self.procedure_result))


def encode_set_axis_state(state: int) -> bytes:
    return struct.pack("<I", state)


def decode_heartbeat(data: bytes, stamp: float) -> Heartbeat:
    if len(data) < 7:
        raise ValueError(f"heartbeat needs 7+ bytes, got {len(data)}")
    axis_error, axis_state, result, traj_done = struct.unpack_from("<IBBB", data)
    return Heartbeat(axis_error, axis_state, result, bool(traj_done), stamp)


def encode_sdo_read(endpoint_id: int) -> bytes:
    # Opcode 0 = read, endpoint (uint16), reserved, value (unused on read)
    return struct.pack("<BHBI", 0, endpoint_id, 0, 0)


def decode_sdo_reply(data: bytes):
    """Return (endpoint_id, raw value bytes) from a TxSdo frame."""
    if len(data) < 5:
        raise ValueError("TxSdo too short")
    _, endpoint_id, _ = struct.unpack_from("<BHB", data)
    return endpoint_id, bytes(data[4:])


class ODriveBus:
    """Thin wrapper over a python-can bus that tracks ODrive heartbeats and SDO replies.

    Opens its own SocketCAN socket, so it can share can0 with the ros2_control plugins.
    Only standard 11-bit frames for the configured node IDs are read; CubeMars
    (extended-ID) frames are ignored.
    """

    def __init__(self, node_ids, channel="can0", interface="socketcan", bus=None):
        import can  # imported here so the pure helpers above work without python-can

        self._can = can
        self.node_ids = set(node_ids)
        if bus is None:
            filters = []
            for nid in self.node_ids:
                for cmd in (CMD_HEARTBEAT, CMD_TXSDO):
                    filters.append({"can_id": arbitration_id(nid, cmd),
                                    "can_mask": 0x7FF, "extended": False})
            bus = can.Bus(channel=channel, interface=interface, can_filters=filters)
        self.bus = bus
        self._lock = threading.Lock()
        self._heartbeats = {}
        self._sdo = {}  # (node_id, endpoint_id) -> (value bytes, stamp)
        self._notifier = can.Notifier(self.bus, [self._on_message])

    def _on_message(self, msg):
        if msg.is_extended_id or msg.is_remote_frame:
            return
        node_id, cmd = split_arbitration_id(msg.arbitration_id)
        if node_id not in self.node_ids:
            return
        now = time.monotonic()
        try:
            if cmd == CMD_HEARTBEAT:
                hb = decode_heartbeat(msg.data, now)
                with self._lock:
                    self._heartbeats[node_id] = hb
            elif cmd == CMD_TXSDO:
                endpoint, value = decode_sdo_reply(msg.data)
                with self._lock:
                    self._sdo[(node_id, endpoint)] = (value, now)
        except ValueError:
            pass  # malformed frame, ignore

    def heartbeat(self, node_id):
        with self._lock:
            return self._heartbeats.get(node_id)

    def sdo_value(self, node_id, endpoint_id):
        with self._lock:
            return self._sdo.get((node_id, endpoint_id))

    def _send(self, node_id, cmd, data=b""):
        self.bus.send(self._can.Message(arbitration_id=arbitration_id(node_id, cmd),
                                        data=data, is_extended_id=False))

    def set_axis_state(self, node_id, state):
        self._send(node_id, CMD_SET_AXIS_STATE, encode_set_axis_state(state))

    def clear_errors(self, node_id):
        self._send(node_id, CMD_CLEAR_ERRORS, bytes(1))

    def request_sdo_read(self, node_id, endpoint_id):
        self._send(node_id, CMD_RXSDO, encode_sdo_read(endpoint_id))

    def shutdown(self):
        self._notifier.stop()
        self.bus.shutdown()
