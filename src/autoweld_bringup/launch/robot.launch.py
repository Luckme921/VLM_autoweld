"""Monitor or MoveIt composition; never requests control or enables the robot."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from autoweld_bringup.control import load_robot_config
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _launch(context):
    mode = LaunchConfiguration("mode").perform(context)
    if mode not in ("monitor", "moveit"):
        raise ValueError("mode must be monitor or moveit")
    config = Path(get_package_share_directory("autoweld_bringup")) / "config/robot.yaml"
    robot = load_robot_config(config)
    bringup = Path(get_package_share_directory("dobot_bringup_v4")) / "launch/dobot_bringup_ros2.launch.py"
    actions = [SetEnvironmentVariable("IP_address", robot["ip"]),
               SetEnvironmentVariable("DOBOT_TYPE", robot["vendor_robot_type"]),
               IncludeLaunchDescription(PythonLaunchDescriptionSource(str(bringup)))]
    if mode == "moveit":
        # The vendor top-level launch also starts action_move_server, whose main()
        # calls rclpy.shutdown() after ROS signal handling already shut it down.
        # Include the same robot model launch and the same vendor server class,
        # but use our guarded process entrypoint to avoid duplicate shutdown.
        moveit = Path(get_package_share_directory(f"{robot['vendor_robot_type']}_moveit")) / "launch/dobot_moveit.launch.py"
        welding = LaunchConfiguration("welding_tcp", default="false").perform(context).lower() == "true"
        if welding:
            moveit = Path(get_package_share_directory("autoweld_calibration")) / "launch/welding_moveit.launch.py"
        actions.append(Node(package="autoweld_bringup", executable="safe_action_move_server",
                            additional_env={"AUTOWELD_PRESERVE_FAULTS": "1" if welding else "0"},
                            output="screen", parameters=[{"trajectory_execution_timeout": 120.0}]))
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(moveit)),
            launch_arguments={"allow_trajectory_execution": LaunchConfiguration("allow_trajectory_execution")}.items()))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("mode", default_value="monitor"),
        DeclareLaunchArgument("allow_trajectory_execution", default_value="false"),
        DeclareLaunchArgument("welding_tcp", default_value="false", choices=["true", "false"]),
        OpaqueFunction(function=_launch),
    ])
