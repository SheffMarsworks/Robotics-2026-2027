# mars_arm_bringup (v0.2)

Starts the MARS arm: 6-DOF arm + lateral gripper, ODrive and CubeMars motors under one
ros2_control controller manager. The model itself is in `mars_arm_description`.

## Names

| Joint | Child link | Motor (config/hardware.yaml) |
|---|---|---|
| base_joint | link_1 | none yet (sim) |
| shoulder_joint | link_2 | ODrive 1 |
| elbow_joint | link_3 | ODrive 2 |
| wrist_p_joint | link_4 | CubeMars 30 |
| wrist_y_joint | link_5 | CubeMars 20 |
| wrist_r_joint | link_6 | CubeMars 10 |
| lat_gripper_joint | link_7 | none yet (sim) |

Frames: `world` -> `base_link` -> ... -> `link_6` -> `tool0` (flange) -> `tcp`.
Home pose = all joints 0 = arm pointing straight up (until the URDF is matched to CAD).

## Files

| File | What it does |
|---|---|
| `config/hardware.yaml` | Motor type, ID and real/mock per joint. **Edit this to switch motors.** |
| `mars_arm_description/urdf/arm.urdf.xacro` | Kinematics, limits, visuals, and one ros2_control block per joint |
| `config/controllers.yaml` | `arm_controller` (6 arm joints), `gripper_controller`, joint states |
| `launch/arm.launch.py` | Controller manager + controllers (real or simulated motors) |
| `launch/view.launch.py` | Model only, with sliders, in RViz. No hardware. For checking against CAD |
| `rviz/view.rviz` | RViz layout (robot model + frames) |
| `scripts/start_arm.sh` | Brings up can0 (unless all motors are simulated) and launches `arm.launch.py` |
| `scripts/setup_can.sh` | Brings a CAN interface up: `./setup_can.sh [interface] [bitrate]`, default can0 at 1 Mbit/s |
| `mars_arm_description/meshes/` | CAD STL files, one per link (see the README there) |
| `mars_arm_bringup/move_arm.py` | Moves each arm joint in turn, then all back |

## Commands

```bash
./scripts/start_arm.sh                                        # motors as hardware.yaml says
./scripts/start_arm.sh mock_joints:=elbow_joint,wrist_p_joint # force joints to sim (no spaces)
./scripts/start_arm.sh use_mock_odrive:=true use_mock_cubemars:=true   # all sim
ros2 run mars_arm_bringup move_arm --ros-args -p scale:=0.5
ros2 launch mars_arm_bringup view.launch.py               # check the model in RViz
```

## Later: MoveIt planning groups (go in the SRDF, made by the MoveIt Setup Assistant)

- `arm`: base_joint ... wrist_r_joint (chain base_link -> tool0)
- `arm_no_wrist`: base_joint, shoulder_joint, elbow_joint
- `gripper`: lat_gripper_joint
- Named state `home`: all joints 0
- End effector: `gripper`, parent link `tool0`; planning frame `world`; tip frame `tcp`
