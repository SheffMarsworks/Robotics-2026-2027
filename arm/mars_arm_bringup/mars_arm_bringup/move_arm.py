#!/usr/bin/env python3
"""Move every joint through a test sequence, one at a time, then all back.

Uses the FollowJointTrajectory action (same interface MoveIt uses).

Run:  ros2 run mars_arm_bringup move_arm
      ros2 run mars_arm_bringup move_arm --ros-args -p scale:=0.5    (smaller moves)
      ros2 run mars_arm_bringup move_arm --ros-args -p step_time:=5.0 (slower moves)
"""
import math

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

# Joint name -> how far it moves (radians, relative to where it starts).
# Sized for bare motors on a desk: 1 turn for the ODrives, ~57 deg for the others.
# Edit these to change how far each one moves.
OFFSETS = {
    "base_joint":      1.0,    # no motor yet (simulated)
    "shoulder_joint":  6.28,   # ODrive id 1  (1 turn)
    "elbow_joint":     6.28,   # ODrive id 2  (1 turn)
    "wrist_p_joint":   1.0,    # CubeMars id 30
    "wrist_y_joint":   1.0,    # CubeMars id 20
    "wrist_r_joint":   1.0,    # CubeMars id 10
}
JOINTS = list(OFFSETS.keys())


def to_duration(seconds):
    sec = int(seconds)
    return Duration(sec=sec, nanosec=int((seconds - sec) * 1e9))


class MoveArm(Node):
    def __init__(self):
        super().__init__("move_arm")
        self.declare_parameter("scale", 1.0)
        self.declare_parameter("step_time", 3.0)
        self.start = None
        self.create_subscription(JointState, "/joint_states", self.on_state, 10)
        self.client = ActionClient(self, FollowJointTrajectory,
                                   "/arm_controller/follow_joint_trajectory")

    def on_state(self, msg):
        if self.start is None and all(j in msg.name for j in JOINTS):
            self.start = [msg.position[msg.name.index(j)] for j in JOINTS]

    def run(self):
        self.get_logger().info(f"Waiting for /joint_states with all joints: {JOINTS}")
        while rclpy.ok() and self.start is None:
            rclpy.spin_once(self, timeout_sec=0.1)
        if self.start is None:
            return
        self.get_logger().info(
            "Start position (rad): " + ", ".join(f"{j}={p:.3f}" for j, p in zip(JOINTS, self.start)))

        bad = [j for j, p in zip(JOINTS, self.start) if math.isnan(p)]
        if bad:
            self.get_logger().error(f"No position data for {bad}. Is that motor connected/configured? Aborting.")
            return

        if not self.client.wait_for_server(timeout_sec=10.0):
            self.get_logger().error("arm_controller action server not found. Is the launch running?")
            return

        scale = self.get_parameter("scale").value
        step = self.get_parameter("step_time").value
        offsets = [scale * OFFSETS[j] for j in JOINTS]

        # Build the sequence: move each joint out in turn (others stay out), then all back.
        traj = JointTrajectory(joint_names=JOINTS)
        current = [0.0] * len(JOINTS)
        t = 0.0
        for i in range(len(JOINTS)):
            current[i] = offsets[i]
            t += step
            traj.points.append(JointTrajectoryPoint(
                positions=[s + o for s, o in zip(self.start, current)],
                time_from_start=to_duration(t)))
        t += step + 1.0
        traj.points.append(JointTrajectoryPoint(
            positions=list(self.start), time_from_start=to_duration(t)))

        self.get_logger().info(f"Sending trajectory: {len(traj.points)} points over {t:.1f} s")
        send = self.client.send_goal_async(FollowJointTrajectory.Goal(trajectory=traj))
        rclpy.spin_until_future_complete(self, send)
        handle = send.result()
        if not handle.accepted:
            self.get_logger().error("Goal rejected (check joint names in controllers.yaml).")
            return

        result = handle.get_result_async()
        rclpy.spin_until_future_complete(self, result)
        res = result.result().result
        if res.error_code == 0:
            self.get_logger().info("Done: all poses reached.")
        else:
            self.get_logger().error(f"Trajectory failed, error_code={res.error_code} ({res.error_string})")


def main():
    rclpy.init()
    node = MoveArm()
    try:
        node.run()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
