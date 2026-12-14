# mars_arm_description

The MARS arm model: `urdf/arm.urdf.xacro` and the CAD meshes in `meshes/`.

Joint names, frames, limits and the `ros2_control` blocks are all in the xacro. Which motors are
real or simulated is set in `mars_arm_bringup/config/hardware.yaml`, which the xacro reads
(pass `hardware_config:=<file>` to use another one).

To start the arm, or view the model, use `mars_arm_bringup`.
