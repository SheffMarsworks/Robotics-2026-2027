#!/usr/bin/env python3
"""Home the MARS arm: ODrive joints to their limit switch, CubeMars joints to a hardstop.

On ~/home_all (std_srvs/Trigger):
  1. Deactivate the gate controllers (arm_controller), so nothing else moves the arm.
  2. For each joint in `order`:
       a. set its ros2_control hardware component INACTIVE, so its plugin stops sending
          setpoints while this node drives the motor and changes its zero
       b. ODrive:   Set_Axis_State(HOMING); the ODrive finds min_endstop itself
          CubeMars: host-side hardstop homing (hardstop_logic.py) at 50 Hz
       c. any failure: stop that motor, leave its component inactive, stop the sequence
       d. set the hardware component ACTIVE again
  3. When every joint is homed, activate the gate controllers (they hold the current pose).

Normal motion is refused until then, because the gate controllers stay inactive. A joint
whose motor goes silent (reboot / power loss loses the zero) is un-homed and the gate
controllers are switched off again.

Topics:   ~/status (diagnostic_msgs/DiagnosticArray, 2 Hz), ~/all_homed (std_msgs/Bool, latched)
Services: ~/home_all, ~/abort (std_srvs/Trigger)
"""
import threading
import time

import rclpy
from controller_manager_msgs.srv import SetHardwareComponentState, SwitchController
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from lifecycle_msgs.msg import State
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Bool
from std_srvs.srv import Trigger

from . import hardstop_logic as hs
from . import homing_logic as od
from .cubemars_can import Conversion, CubeMarsBus
from .odrive_can import AXIS_STATE_HOMING, AXIS_STATE_IDLE, ODriveBus

LOOP_DT = 0.02  # s, 50 Hz

ODRIVE_DEFAULTS = {"node_id": 0, "timeout": 30.0, "start_timeout": 1.0, "heartbeat_timeout": 0.5,
                   "endstop_endpoint_id": -1}
CUBEMARS_DEFAULTS = {"can_id": 0, "gear_ratio": 36.0, "pole_pairs": 14, "position_scale": 1.0,
                     **vars(hs.HardstopParams())}


class ODriveJoint:
    kind = "odrive"

    def __init__(self, name, cfg, bus):
        self.name, self.bus, self.node_id = name, bus, int(cfg["node_id"])
        self.endpoint = int(cfg["endstop_endpoint_id"])
        self.hb_timeout = float(cfg["heartbeat_timeout"])
        self.homer = od.JointHomer(name, od.HomingLimits(
            timeout=float(cfg["timeout"]), start_timeout=float(cfg["start_timeout"]),
            heartbeat_timeout=self.hb_timeout))

    homed = property(lambda s: s.homer.state == od.JointState.HOMED)
    active = property(lambda s: s.homer.active)
    state = property(lambda s: s.homer.state.value)
    reason = property(lambda s: s.homer.reason)

    def online(self):
        return self.bus.heartbeat(self.node_id) is not None

    def _do(self, action):
        if action == od.Action.SEND_HOMING:
            self.bus.set_axis_state(self.node_id, AXIS_STATE_HOMING)
        elif action == od.Action.SEND_IDLE:
            self.bus.set_axis_state(self.node_id, AXIS_STATE_IDLE)

    def start(self, now):
        self._do(self.homer.start(now))

    def step(self, now):
        self._do(self.homer.step(now, self.bus.heartbeat(self.node_id)))

    def abort(self):
        self._do(self.homer.abort())

    def watch(self, now):
        return od.watch_homed(self.homer, now, self.bus.heartbeat(self.node_id), self.hb_timeout)

    def poll(self):
        if self.endpoint >= 0:
            self.bus.request_sdo_read(self.node_id, self.endpoint)

    def status_values(self):
        hb = self.bus.heartbeat(self.node_id)
        sw = "not polled"
        if self.endpoint >= 0:
            v = self.bus.sdo_value(self.node_id, self.endpoint)
            sw = "unknown" if v is None or time.monotonic() - v[1] > 1.0 else (
                "PRESSED" if v[0][0] else "released")
        return {"method": "limit switch (ODrive HOMING)", "hardware": f"odrive node {self.node_id}",
                "min_endstop": sw, "axis_state": hb.state_name if hb else "no heartbeat",
                "axis_error": f"0x{hb.axis_error:08X}" if hb else ""}


class CubeMarsJoint:
    kind = "cubemars"

    def __init__(self, name, cfg, bus):
        self.name, self.bus, self.can_id = name, bus, int(cfg["can_id"])
        defaults = hs.HardstopParams()
        params = hs.HardstopParams(**{k: type(v)(cfg[k]) for k, v in vars(defaults).items()})
        self.homer = hs.HardstopHomer(name, params)

    homed = property(lambda s: s.homer.state == hs.HSState.HOMED)
    active = property(lambda s: s.homer.active)
    state = property(lambda s: s.homer.state.value)
    reason = property(lambda s: s.homer.reason)

    def online(self):
        return self.bus.feedback(self.can_id) is not None

    def _do(self, cmds):
        for c in cmds:
            if c.kind == "current":
                self.bus.send_current(self.can_id, c.value)
            elif c.kind == "brake":
                self.bus.send_brake(self.can_id, c.value)
            elif c.kind == "pos_speed":
                self.bus.send_position_speed(self.can_id, c.value, c.speed, c.accel)
            elif c.kind == "set_origin":
                self.bus.set_origin(self.can_id, permanent=False)

    def start(self, now):
        self._do(self.homer.start(now))

    def step(self, now):
        self._do(self.homer.step(now, self.bus.feedback(self.can_id)))

    def abort(self):
        self._do(self.homer.abort())

    def watch(self, now):
        return hs.watch_homed(self.homer, now, self.bus.feedback(self.can_id),
                              self.homer.p.feedback_timeout * 2.5)

    def poll(self):
        pass

    def status_values(self):
        fb = self.bus.feedback(self.can_id)
        stop = self.homer.stop_position
        return {"method": "hardstop (host)", "hardware": f"cubemars id {self.can_id}",
                "stop_found_at": f"{stop:.3f} rad" if stop is not None else "",
                "current_A": f"{fb.current:.2f}" if fb else "no feedback",
                "motor_error": fb.error_name if fb else ""}


class HomingNode(Node):
    def __init__(self, odrive_bus=None, cubemars_bus=None):
        super().__init__("arm_homing")
        gp = lambda n: self.get_parameter(n).value  # noqa: E731
        self.declare_parameter("can_interface", "can0")
        self.declare_parameter("order", ["wrist_p_joint", "elbow_joint", "shoulder_joint"])
        self.declare_parameter("gate_controllers", ["arm_controller"])
        self.declare_parameter("manage_hardware_components", True)
        self.declare_parameter("controller_manager", "/controller_manager")
        self.declare_parameter("home_on_start", False)

        self.order = list(gp("order"))
        cfgs = {}
        for j in self.order:
            kind = self.declare_parameter(f"{j}.type", "").value
            if kind not in ("odrive", "cubemars"):
                raise ValueError(f"{j}.type must be 'odrive' or 'cubemars', got '{kind}'")
            defaults = ODRIVE_DEFAULTS if kind == "odrive" else CUBEMARS_DEFAULTS
            cfg = {k: self.declare_parameter(f"{j}.{k}", v).value for k, v in defaults.items()}
            cfg["hardware_component"] = self.declare_parameter(f"{j}.hardware_component", f"{j}_hw").value
            cfgs[j] = (kind, cfg)

        chan = gp("can_interface")
        od_ids = [int(c["node_id"]) for k, c in cfgs.values() if k == "odrive"]
        cm_conv = {int(c["can_id"]): Conversion(float(c["gear_ratio"]), int(c["pole_pairs"]),
                                                float(c["position_scale"]))
                   for k, c in cfgs.values() if k == "cubemars"}
        self.odrive_bus = odrive_bus or (ODriveBus(od_ids, channel=chan) if od_ids else None)
        self.cubemars_bus = cubemars_bus or (CubeMarsBus(cm_conv, channel=chan) if cm_conv else None)

        self.joints, self.hw_component = {}, {}
        for j, (kind, cfg) in cfgs.items():
            self.joints[j] = (ODriveJoint(j, cfg, self.odrive_bus) if kind == "odrive"
                              else CubeMarsJoint(j, cfg, self.cubemars_bus))
            self.hw_component[j] = cfg["hardware_component"]

        self.manage_hw = bool(gp("manage_hardware_components"))
        self.gate_controllers = [c for c in gp("gate_controllers") if c]
        self._busy = threading.Lock()
        self._abort = threading.Event()
        self.arm_state, self.arm_reason = "NOT_HOMED", ""

        cm = gp("controller_manager")
        clients = ReentrantCallbackGroup()
        self.switch_cli = self.create_client(SwitchController, f"{cm}/switch_controller",
                                             callback_group=clients)
        self.hw_cli = self.create_client(SetHardwareComponentState,
                                         f"{cm}/set_hardware_component_state", callback_group=clients)

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.status_pub = self.create_publisher(DiagnosticArray, "~/status", 10)
        self.homed_pub = self.create_publisher(Bool, "~/all_homed", latched)
        self.create_service(Trigger, "~/home_all", self.on_home_all,
                            callback_group=MutuallyExclusiveCallbackGroup())
        self.create_service(Trigger, "~/abort", self.on_abort, callback_group=ReentrantCallbackGroup())
        timers = MutuallyExclusiveCallbackGroup()
        self.create_timer(0.5, self.publish_status, callback_group=timers)
        self.create_timer(0.1, self.watchdog, callback_group=timers)
        self.create_timer(0.2, self.poll, callback_group=timers)
        self._publish_all_homed()

        if gp("home_on_start"):
            self.get_logger().warn("home_on_start is set: homing starts once the controller manager is up")
            threading.Thread(target=self._home_on_start, daemon=True).start()
        self.get_logger().info("homing order: " + ", ".join(
            f"{j} ({self.joints[j].kind})" for j in self.order))

    # ------------------------------------------------------------ services
    def on_home_all(self, _req, res):
        if not self._busy.acquire(blocking=False):
            res.success, res.message = False, "homing already running"
            return res
        try:
            self._abort.clear()
            res.success, res.message = self.home_all()
        finally:
            self._busy.release()
        return res

    def on_abort(self, _req, res):
        self._abort.set()
        for jt in self.joints.values():
            if jt.active:
                jt.abort()
        res.success, res.message = True, "abort requested"
        return res

    def _home_on_start(self):
        if not self.switch_cli.wait_for_service(timeout_sec=60.0):
            self.get_logger().error("controller manager not found; not homing on start")
            return
        time.sleep(2.0)
        with self._busy:
            ok, msg = self.home_all()
        (self.get_logger().info if ok else self.get_logger().error)(msg)

    # ------------------------------------------------------------ sequence
    def home_all(self):
        self.arm_state, self.arm_reason = "HOMING", ""
        self._publish_all_homed()
        if not self._switch_controllers(deactivate=self.gate_controllers):
            return self._arm_fault("could not deactivate " + ", ".join(self.gate_controllers))
        for j in self.order:
            ok, msg = self.home_joint(j)
            if not ok:
                return self._arm_fault(f"{j}: {msg}")
        if not all(jt.homed for jt in self.joints.values()):
            return self._arm_fault("a joint lost its home during the sequence")
        if not self._switch_controllers(activate=self.gate_controllers):
            return self._arm_fault("homed, but could not activate " + ", ".join(self.gate_controllers))
        self.arm_state = "READY"
        self._publish_all_homed()
        return True, "all joints homed: " + ", ".join(self.order)

    def home_joint(self, j):
        jt, log = self.joints[j], self.get_logger()
        if self._abort.is_set():
            return False, "aborted"
        if not jt.online():
            return False, "no feedback from its motor"
        if self.manage_hw and not self._set_hw_state(j, State.PRIMARY_STATE_INACTIVE, "inactive"):
            return False, f"could not set {self.hw_component[j]} inactive"

        log.info(f"{j}: homing ({jt.kind})")
        jt.start(time.monotonic())
        while jt.active:
            if self._abort.is_set():
                jt.abort()
                break
            time.sleep(LOOP_DT)
            jt.step(time.monotonic())

        if not jt.homed:
            # Component stays inactive: its plugin must not command an un-homed motor.
            log.error(f"{j}: homing FAILED: {jt.reason}")
            return False, jt.reason or "aborted"
        log.info(f"{j}: homed")
        if self.manage_hw and not self._set_hw_state(j, State.PRIMARY_STATE_ACTIVE, "active"):
            return False, f"could not set {self.hw_component[j]} active"
        return True, "homed"

    def _arm_fault(self, reason):
        self.arm_state, self.arm_reason = "FAULT", reason
        self._publish_all_homed()
        return False, reason

    # ------------------------------------------------------------ monitoring
    def watchdog(self):
        now = time.monotonic()
        lost = [j for j, jt in self.joints.items() if jt.watch(now)]
        if lost and self.arm_state == "READY":
            self.get_logger().error(f"lost home on {lost}; deactivating {self.gate_controllers}")
            self.arm_state, self.arm_reason = "NOT_HOMED", f"lost home on {', '.join(lost)}"
            self._publish_all_homed()
            threading.Thread(target=self._switch_controllers,
                             kwargs={"deactivate": self.gate_controllers}, daemon=True).start()

    def poll(self):
        for jt in self.joints.values():
            jt.poll()

    def publish_status(self):
        arr = DiagnosticArray()
        arr.header.stamp = self.get_clock().now().to_msg()
        level = {"READY": DiagnosticStatus.OK, "HOMING": DiagnosticStatus.OK,
                 "NOT_HOMED": DiagnosticStatus.WARN, "FAULT": DiagnosticStatus.ERROR}[self.arm_state]
        arr.status.append(DiagnosticStatus(level=level, name="arm_homing: arm", message=self.arm_state,
                                           values=[KeyValue(key="reason", value=self.arm_reason)]))
        for j in self.order:
            jt = self.joints[j]
            lvl = (DiagnosticStatus.OK if jt.homed else
                   DiagnosticStatus.ERROR if jt.state == "FAILED" else DiagnosticStatus.WARN)
            sv = jt.status_values()
            vals = [KeyValue(key="reason", value=jt.reason)] + [
                KeyValue(key=k, value=str(v)) for k, v in sv.items()]
            arr.status.append(DiagnosticStatus(level=lvl, name=f"arm_homing: {j}", message=jt.state,
                                               hardware_id=sv["hardware"], values=vals))
        self.status_pub.publish(arr)

    def _publish_all_homed(self):
        self.homed_pub.publish(Bool(data=self.arm_state == "READY"))

    # ------------------------------------------------------------ controller manager
    def _call(self, client, req, timeout=5.0):
        if not client.wait_for_service(timeout_sec=timeout):
            self.get_logger().error(f"service {client.srv_name} not available")
            return None
        fut = client.call_async(req)
        end = time.monotonic() + timeout
        while not fut.done() and time.monotonic() < end:
            time.sleep(0.01)
        return fut.result() if fut.done() else None

    def _switch_controllers(self, activate=(), deactivate=()):
        if not activate and not deactivate:
            return True
        req = SwitchController.Request()
        req.activate_controllers = list(activate)
        req.deactivate_controllers = list(deactivate)
        req.strictness = SwitchController.Request.STRICT if activate else SwitchController.Request.BEST_EFFORT
        req.timeout.sec = 3
        res = self._call(self.switch_cli, req)
        return bool(res and res.ok)

    def _set_hw_state(self, j, state_id, label):
        req = SetHardwareComponentState.Request()
        req.name = self.hw_component[j]
        req.target_state = State(id=state_id, label=label)
        res = self._call(self.hw_cli, req)
        return bool(res and res.ok)

    def destroy_node(self):
        for jt in self.joints.values():
            if jt.active:
                jt.abort()
        for b in (self.odrive_bus, self.cubemars_bus):
            if b:
                b.shutdown()
        super().destroy_node()


def main():
    rclpy.init()
    node = HomingNode()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
