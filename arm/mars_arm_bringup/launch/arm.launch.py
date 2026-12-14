"""Bring up the whole arm under ONE controller manager.

Which motors are real or simulated comes from config/hardware.yaml.
Overrides from the command line (or via start_arm.sh):

  ros2 launch mars_arm_bringup arm.launch.py                              # as hardware.yaml says
  ros2 launch mars_arm_bringup arm.launch.py mock_joints:=elbow_joint     # force one joint to sim
  ros2 launch mars_arm_bringup arm.launch.py mock_joints:=elbow_joint,wrist_p_joint
  ros2 launch mars_arm_bringup arm.launch.py use_mock_odrive:=true use_mock_cubemars:=true  # no hardware
  ros2 launch mars_arm_bringup arm.launch.py rviz:=true                   # also open RViz
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.substitutions import (Command, FindExecutable, LaunchConfiguration,
                                  PathJoinSubstitution)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg = FindPackageShare("mars_arm_bringup")
    desc = FindPackageShare("mars_arm_description")

    args = [
        DeclareLaunchArgument("hardware_config",
                              default_value=PathJoinSubstitution([pkg, "config", "hardware.yaml"])),
        DeclareLaunchArgument("mock_joints", default_value='""'),
        DeclareLaunchArgument("use_mock_odrive", default_value="false"),
        DeclareLaunchArgument("use_mock_cubemars", default_value="false"),
        DeclareLaunchArgument("can_interface", default_value="can0"),
        DeclareLaunchArgument("use_meshes", default_value="false"),
        DeclareLaunchArgument("rviz", default_value="false"),
    ]

    robot_description = {
        "robot_description": ParameterValue(
            Command([
                FindExecutable(name="xacro"), " ",
                PathJoinSubstitution([desc, "urdf", "arm.urdf.xacro"]),
                " hardware_config:=", LaunchConfiguration("hardware_config"),
                " mock_joints:=", LaunchConfiguration("mock_joints"),
                " use_mock_odrive:=", LaunchConfiguration("use_mock_odrive"),
                " use_mock_cubemars:=", LaunchConfiguration("use_mock_cubemars"),
                " can_interface:=", LaunchConfiguration("can_interface"),
                " use_meshes:=", LaunchConfiguration("use_meshes"),
            ]),
            value_type=str)
    }
    controllers = PathJoinSubstitution([pkg, "config", "controllers.yaml"])

    control_node = Node(
        package="controller_manager", executable="ros2_control_node",
        parameters=[robot_description, controllers], output="screen")

    robot_state_pub = Node(
        package="robot_state_publisher", executable="robot_state_publisher",
        parameters=[robot_description], output="screen")

    def spawner(name):
        return Node(package="controller_manager", executable="spawner",
                    arguments=[name, "-c", "/controller_manager"])

    jsb = spawner("joint_state_broadcaster")
    arm = spawner("arm_controller")
    gripper = spawner("gripper_controller")

    # Start in order: joint states first, then the arm, then the gripper.
    arm_after_jsb = RegisterEventHandler(OnProcessExit(target_action=jsb, on_exit=[arm]))
    gripper_after_arm = RegisterEventHandler(OnProcessExit(target_action=arm, on_exit=[gripper]))

    rviz = Node(
        package="rviz2", executable="rviz2",
        arguments=["-d", PathJoinSubstitution([pkg, "rviz", "view.rviz"])],
        condition=IfCondition(LaunchConfiguration("rviz")), output="screen")

    return LaunchDescription(args + [control_node, robot_state_pub, jsb,
                                     arm_after_jsb, gripper_after_arm, rviz])
