"""Start the arm homing node. Run it alongside mars_arm_bringup's arm.launch.py.

  ros2 launch mars_arm_homing homing.launch.py
  ros2 service call /arm_homing/home_all std_srvs/srv/Trigger
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    config = PathJoinSubstitution([FindPackageShare("mars_arm_homing"), "config", "homing.yaml"])
    return LaunchDescription([
        DeclareLaunchArgument("config", default_value=config),
        DeclareLaunchArgument("can_interface", default_value="can0"),
        Node(package="mars_arm_homing", executable="arm_homing", name="arm_homing",
             output="screen",
             parameters=[LaunchConfiguration("config"),
                         {"can_interface": LaunchConfiguration("can_interface")}]),
    ])
