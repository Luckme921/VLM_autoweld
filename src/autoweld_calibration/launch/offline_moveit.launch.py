"""Offline-only CR5 planning model with a YAML-derived welding_tcp.

No DOBOT driver, controller manager, hardware interface, or execution server is launched.
"""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from autoweld_calibration.welding_model import move_group_environment, rviz_environment, welding_model


def generate_launch_description():
    parameters = welding_model()
    parameters["allow_trajectory_execution"] = False
    parameters["moveit_manage_controllers"] = False
    parameters.pop("moveit_controller_manager", None)
    parameters.pop("moveit_simple_controller_manager", None)
    parameters["disable_capabilities"] = (
        "move_group/MoveGroupExecuteTrajectoryAction move_group/MoveGroupMoveAction"
    )
    parameters["publish_robot_description"] = True
    parameters["publish_robot_description_semantic"] = True

    return LaunchDescription([
        DeclareLaunchArgument("use_rviz", default_value="true"),
        DeclareLaunchArgument("rviz_config", default_value=str(
            Path(get_package_share_directory("cr5_moveit")) / "config/moveit.rviz")),
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            parameters=[{"robot_description": parameters["robot_description"]}],
            output="screen",
        ),
        Node(
            package="joint_state_publisher",
            executable="joint_state_publisher",
            parameters=[{"robot_description": parameters["robot_description"]}],
            output="screen",
        ),
        Node(
            package="moveit_ros_move_group",
            executable="move_group",
            additional_env=move_group_environment(),
            parameters=[parameters],
            output="screen",
        ),
        Node(
            package="rviz2",
            executable="rviz2",
            additional_env=rviz_environment(),
            arguments=["-d", LaunchConfiguration("rviz_config")],
            parameters=[{k: parameters[k] for k in (
                "robot_description", "robot_description_semantic", "robot_description_kinematics")}],
            condition=IfCondition(LaunchConfiguration("use_rviz")),
            output="screen",
        ),
    ])
