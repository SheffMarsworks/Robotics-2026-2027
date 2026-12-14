# mars_arm_test (v0.2)

MARS arm bring-up: 6-DOF arm + lateral gripper, ODrive and CubeMars motors under one
ros2_control controller manager.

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
| `urdf/arm.urdf.xacro` | Kinematics, limits, visuals, and one ros2_control block per joint |
| `config/controllers.yaml` | `arm_controller` (6 arm joints), `gripper_controller`, joint states |
| `launch/arm.launch.py` | Controller manager + controllers (real or simulated motors) |
| `launch/view.launch.py` | Model only, with sliders, in RViz. No hardware. For checking against CAD |
| `rviz/view.rviz` | RViz layout (robot model + frames) |
| `meshes/` | CAD STL files, one per link (see meshes/README.md) |
| `mars_arm_test/move_arm.py` | Moves each arm joint in turn, then all back |

## Commands

```bash
./start_test.sh                                        # motors as hardware.yaml says
./start_test.sh mock_joints:=elbow_joint,wrist_p_joint # force joints to sim (no spaces)
./start_test.sh use_mock_odrive:=true use_mock_cubemars:=true   # all sim
ros2 run mars_arm_test move_arm --ros-args -p scale:=0.5
ros2 launch mars_arm_test view.launch.py               # check the model in RViz
```

## Later: MoveIt planning groups (go in the SRDF, made by the MoveIt Setup Assistant)

- `arm`: base_joint ... wrist_r_joint (chain base_link -> tool0)
- `arm_no_wrist`: base_joint, shoulder_joint, elbow_joint
- `gripper`: lat_gripper_joint
- Named state `home`: all joints 0
- End effector: `gripper`, parent link `tool0`; planning frame `world`; tip frame `tcp`
