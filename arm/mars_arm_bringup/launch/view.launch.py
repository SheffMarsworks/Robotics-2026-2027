"""View the arm model in RViz with sliders. NO hardware, NO controllers.

Use this to check the URDF against the CAD model (lengths, axes, home pose).
Runs fine on a laptop / WSL.

  ros2 launch mars_arm_bringup view.launch.py
  ros2 launch mars_arm_bringup view.launch.py use_meshes:=true    # show CAD meshes
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import (Command, FindExecutable, LaunchConfiguration,
                                  PathJoinSubstitution)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg = FindPackageShare("mars_arm_bringup")
    desc = FindPackageShare("mars_arm_description")

    args = [DeclareLaunchArgument("use_meshes", default_value="false")]

    robot_description = {
        "robot_description": ParameterValue(
            Command([
                FindExecutable(name="xacro"), " ",
                PathJoinSubstitution([desc, "urdf", "arm.urdf.xacro"]),
                " hardware_config:=", PathJoinSubstitution([pkg, "config", "hardware.yaml"]),
                " use_meshes:=", LaunchConfiguration("use_meshes"),
            ]),
            value_type=str)
    }

    return LaunchDescription(args + [
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[robot_description], output="screen"),
        Node(package="joint_state_publisher_gui", executable="joint_state_publisher_gui",
             output="screen"),
        Node(package="rviz2", executable="rviz2",
             arguments=["-d", PathJoinSubstitution([pkg, "rviz", "view.rviz"])],
             output="screen"),
    ])
