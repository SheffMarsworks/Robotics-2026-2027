# mars_arm_homing (v0.2)

Homes the MARS arm, one joint at a time, and keeps `arm_controller` off until it is done.

| Joint | Motor | Method |
|---|---|---|
| shoulder_joint, elbow_joint | ODrive 1, 2 | **Limit switch**, using the ODrive's built-in `HOMING` |
| wrist_p/y/r_joint | CubeMars 30, 20, 10 | **Hardstop**, done by this node: push into a mechanical stop with a capped current |

CubeMars drivers have no homing or switch input of their own (AK driver manual v1.0.17),
so hardstop homing for the wrist runs on the Jetson over CAN.

**Status:** 26 unit tests pass for the CAN messages and both state machines, including a
simulated wrist pushed into a stop. The ROS node has not been run yet; there was no ROS
install to test it. Bench-test before relying on it (checklist at the end).

## How it works

`ros2 service call /arm_homing/home_all std_srvs/srv/Trigger`:

1. Deactivates `arm_controller`.
2. For each joint in `order` (default: wrist pitch, elbow, shoulder):
   1. Sets its hardware component `<joint>_hw` **inactive**, so its ros2_control plugin stops
      sending commands while this node drives the motor and changes its zero.
   2. Homes it (below). Any failure stops the motor and the whole sequence.
   3. Sets the hardware component **active** again.
3. When all are homed, activates `arm_controller`. It starts by holding the current pose.

A joint is un-homed, and `arm_controller` switched off, if its motor stops reporting.
A reboot or power loss loses the zero on both motor types.

### ODrive: limit switch

Sends `Set_Axis_State(HOMING)`. The ODrive drives to `min_endstop`, sets its position to
`min_endstop.offset`, moves to 0 and goes IDLE. The node fails it on: timeout (missed or broken
switch), any axis error, lost heartbeat, or the ODrive refusing HOMING. On failure: IDLE.

### CubeMars: hardstop

1. **Seek:** a host speed loop drives toward the stop at `seek_speed`. Its current
   command is clamped to `±max_current`, so the torque into the stop can never exceed that cap.
   **At the stop** = current at the cap and speed below `stall_speed` for `stall_time`.
2. **Move:** a position-speed move of `home_offset` away from the stop.
3. **Zero:** hold with current brake, send Set Origin (temporary), keep holding.
4. **Verify:** feedback must now read ~0, then it holds position 0.

It fails (and holds with `brake_current`) on: no feedback, a motor error code, no stop within
`max_search` (stop missing or wrong `direction`), `timeout`, the move not finishing, current over
`move_max_current` while moving, or the origin not taking.

## Interfaces

| Name | Type | What |
|---|---|---|
| `/arm_homing/home_all` | std_srvs/Trigger | Home every joint in `order` (blocks until done) |
| `/arm_homing/abort` | std_srvs/Trigger | Stop homing now |
| `/arm_homing/status` | diagnostic_msgs/DiagnosticArray, 2 Hz | Arm state + per joint: state, reason, switch/stop, current, errors |
| `/arm_homing/all_homed` | std_msgs/Bool, latched | True only when ready for normal motion |

## Safety notes, read before first run

- **ODrive failure = IDLE = unpowered.** The shoulder/elbow will drop under gravity. Support the arm.
- The ODrive's search has **no distance limit of its own**: `timeout` is the limit. Set it to the
  longest travel to the switch (motor turns) / `homing_speed` + a few seconds.
- ODrive units are **motor turns** (no gear ratio in the ODrive or its plugin).
- **Hardstops must be solid mechanical stops** that can take `max_current` continuously,
  not cable ties or 3D-printed tabs. Start with `max_current: 1.0` or lower. Raise it only if
  the joint stalls before reaching the stop (friction or gravity).
- Hardstop repeatability depends on how stiff the stop and gearbox are. Expect a little
  less repeatability than a switch.
- `position_scale` must be right, or `home_offset` and the move off the stop will be wrong.
  See bench step 2.
- Set `home_offset` > 0 so the joint never sits pressed against its stop at zero.

## One-time ODrive setup (odrivetool, per ODrive)

Hall-effect or optical switch, open-collector output to a GPIO, pull-up to 3.3 V.
On S1/Pro isolated IO pins there is no internal pull-up: fit an external one.

```python
odrv.config.gpio<N>_mode = GpioMode.DIGITAL        # DIGITAL_PULL_UP if your pin supports it
ax = odrv.axis0
ax.min_endstop.config.gpio_num = <N>
ax.min_endstop.config.is_active_high = False        # open-collector pulls low when triggered
ax.min_endstop.config.offset = <switch position in motor turns, relative to the joint zero>
ax.min_endstop.config.debounce_ms = 20
ax.min_endstop.config.enabled = True
ax.controller.config.homing_speed = 0.5             # turns/s toward min_endstop (negative = other way)
ax.controller.config.vel_ramp_rate = 2              # turns/s^2 during the search
ax.trap_traj.config.vel_limit = 1                   # used for the move to zero after the switch
ax.trap_traj.config.accel_limit = 2
ax.trap_traj.config.decel_limit = 2
odrv.save_configuration()
```

Check the switch with `odrv.axis0.min_endstop.state` (True = pressed) before homing.

## Change needed in mars_arm_bringup

Start `arm_controller` inactive, so the arm refuses normal motion until homed.
In `launch/arm.launch.py`:

```python
def spawner(name, *extra):
    return Node(package="controller_manager", executable="spawner",
                arguments=[name, "-c", "/controller_manager", *extra])
...
arm = spawner("arm_controller", "--inactive")
```

## Run

```bash
colcon build --packages-select mars_arm_homing && source install/setup.bash
sudo apt install python3-can                      # or: pip install python-can
ros2 launch mars_arm_bringup arm.launch.py        # terminal 1
ros2 launch mars_arm_homing homing.launch.py      # terminal 2
ros2 service call /arm_homing/home_all std_srvs/srv/Trigger
ros2 topic echo /arm_homing/status
python3 -m pytest src/Robotics-2026-2027/arm/mars_arm_homing/test        # unit tests, no hardware
```

To home a single joint while testing, set `order` to just that joint.

## Bench checklist (one joint at a time, arm supported)

1. **Plugin hand-over:** with the arm launched, call
   `ros2 control set_hardware_component_state wrist_p_joint_hw inactive`, then send the motor a
   command with `cansend`. Check that the plugin does not fight it, and that the joint **does not
   jump** when you set it `active` again. Do the same for an ODrive joint. If either one jumps,
   stop and set `manage_hardware_components: false` while we look at the plugin.
2. **CubeMars units:** command a 90° joint move with the plugin, then read
   `/joint_states`. If it moved 90°/36, set `position_scale: 36.0`.
3. **Direction:** the first hardstop run with `max_current: 0.5`. It must move toward the stop.
   If it goes the other way, flip `direction`.
4. **Missing stop:** set `max_search` smaller than the distance to the stop. It must fail and hold.
5. **Missed ODrive switch:** disconnect it, then home. It must fail on the timeout.
6. **Repeatability:** home 5 times, and check the joint zero lands in the same place each time.
7. **Power loss:** power-cycle one motor. Status must go NOT_HOMED and `arm_controller` must turn off.

Requires ODrive firmware 0.6.x (S1, Pro, Micro). ODrive v3.6 (0.5.x) uses a different heartbeat.
