# Robotics-2026-2027

ROS 2 code for Project MarsWorks' rover (2026-2027): the robotic arm, controlled by the rover's NVIDIA Jetson, and the rover's CAN drive code.

Built for **ROS 2 Humble** on **Ubuntu 22.04** (the Jetson runs both).

The full guide for the team, including what changed from the old layout, is the **Robotic Arm Workspace** document in the team Google Drive.

## What's in the repo

```
Robotics-2026-2027/
├── README.md
├── arm.repos                  # third party drivers, pinned by commit (downloaded by vcstool)
├── setup_workspace.sh         # downloads the drivers and builds the arm in one go
├── arm/
│   ├── mars_arm_description/  # the arm model: URDF and CAD meshes, no motor drivers needed
│   ├── mars_arm_bringup/      # launch files, motor and controller config, start scripts
│   └── mars_arm_homing/       # homes the joints (limit switches and hard stops), with unit tests
├── drive/                     # rover drive over CAN (ODrive), separate from the arm
└── foxglove/                  # exported Foxglove layouts
```

| Package | What it does |
| --- | --- |
| `mars_arm_description` | `urdf/arm.urdf.xacro` (joints, links, limits, `ros2_control` blocks) and `meshes/` |
| `mars_arm_bringup` | `arm.launch.py` starts the arm under one controller manager, with each motor real or simulated. `config/hardware.yaml` says which motor drives which joint. Also `move_arm`, a test that moves each joint in turn |
| `mars_arm_homing` | Homes each real joint so its zero is correct. Unit tested; not yet run on the real arm |
| `odrive_multi_can` (in `drive/`) | Rover drive motors over CAN. Not built with the arm |

### Third party code

`arm.repos` lists the motor drivers at fixed versions. They aren't copied into this repo: `setup_workspace.sh` downloads them into `src/third_party/` next to it.

| Driver | Source | Used for |
| --- | --- | --- |
| `ros_odrive` | [odriverobotics/ros_odrive](https://github.com/odriverobotics/ros_odrive) | Shoulder and elbow (ODrive) |
| `cubemars_hardware` | [OpenFieldAutomation-OFA/cubemars_hardware](https://github.com/OpenFieldAutomation-OFA/cubemars_hardware) | Wrist (CubeMars) |

## Setting up

The repo goes inside the `src` folder of a ROS 2 workspace. On the Jetson the workspace is `~/robot_arm_ws` and is already set up, so skip to **Building after changes**.

On a new machine:

```bash
sudo apt install python3-vcstool
mkdir -p ~/robot_arm_ws/src && cd ~/robot_arm_ws/src
git clone https://github.com/SheffMarsworks/Robotics-2026-2027.git
./Robotics-2026-2027/setup_workspace.sh
```

The script:

1. Downloads the drivers in `arm.repos` into `src/third_party/`.
2. Adds `COLCON_IGNORE` to the parts of `ros_odrive` we don't use.
3. Installs anything missing with `rosdep` (may ask for the sudo password).
4. Builds the arm with `colcon`.

You should see `Summary: 5 packages finished`. Warnings about "unused parameter" from `odrive_ros2_control` are normal; they come from the ODrive library.

Options: `--no-rosdep` skips the install step, and `--no-build` stops before building. Running the script again is safe.

### Building after changes

```bash
cd ~/robot_arm_ws/src/Robotics-2026-2027
git pull
./setup_workspace.sh
```

To run the homing tests:

```bash
cd ~/robot_arm_ws
source install/setup.bash
python3 -m pytest src/Robotics-2026-2027/arm/mars_arm_homing/test -q
```

## Running the arm

### Simulated motors

Start each terminal with:

```bash
cd ~/robot_arm_ws
source install/setup.bash
```

Then:

```bash
# Terminal 1: the arm, with every motor simulated
./src/Robotics-2026-2027/arm/mars_arm_bringup/scripts/start_arm.sh use_mock_odrive:=true use_mock_cubemars:=true

# Terminal 2: check every component is mock_components/GenericSystem, then start the Foxglove bridge
ros2 control list_hardware_components
ros2 launch foxglove_bridge foxglove_bridge_launch.xml

# Terminal 3: move each joint in turn
ros2 run mars_arm_bringup move_arm
```

**Both mock options are needed.** `config/hardware.yaml` sets some joints to real, so without them the launch drives the real motors.

To see the arm, connect Foxglove to `ws://jetson:8765` (over Tailscale) and add a 3D panel with a URDF layer on the `/robot_description` topic.

### Real motors

> **This moves the real arm.** Only with the arm supported, someone at the emergency stop, and the arm team present.

```bash
cd ~/robot_arm_ws
source install/setup.bash
./src/Robotics-2026-2027/arm/mars_arm_bringup/scripts/start_arm.sh
```

`start_arm.sh` brings up `can0` at 1 Mbit/s (with sudo), launches the arm, and takes `can0` down again on Ctrl+C. Which joints are real comes from `config/hardware.yaml`. To keep some joints simulated, add for example `mock_joints:=elbow_joint`.

On the assembled arm, never run `move_arm` at its default size. Use `ros2 run mars_arm_bringup move_arm --ros-args -p scale:=0.05` or smaller.

### Launch options

| Option | Default | What it does |
| --- | --- | --- |
| `use_mock_odrive` | `false` | Simulate every ODrive joint |
| `use_mock_cubemars` | `false` | Simulate every CubeMars joint |
| `mock_joints` | empty | Simulate the listed joints, e.g. `elbow_joint,wrist_p_joint` (no spaces) |
| `hardware_config` | `mars_arm_bringup/config/hardware.yaml` | A different motor setup file |
| `can_interface` | `can0` | CAN interface for the motors |
| `use_meshes` | `false` | Show CAD meshes from `mars_arm_description/meshes/` instead of simple shapes |
| `rviz` | `false` | Also open RViz (needs a screen, so not on the Jetson) |

## Making changes

- Work on a branch and open a pull request into `main`. Please don't push straight to `main`.
- Test with simulated motors before anything runs on the real arm.
- Each package's README has more detail on that package.
- Questions: Jake or Ben on the robotics team.

## Licence

MIT, see [LICENSE](LICENSE).