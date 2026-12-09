"""Live model for robot.launch.py. Joint states and the action server come from bringup."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from autoweld_calibration.welding_model import move_group_environment, rviz_environment, welding_model


def generate_launch_description():
    model = welding_model()
    execution = ParameterValue(LaunchConfiguration("allow_trajectory_execution"), value_type=bool)
    rviz = Path(get_package_share_directory("autoweld_calibration")) / "config/seam_review.rviz"
    return LaunchDescription([
        DeclareLaunchArgument("allow_trajectory_execution", default_value="false"),
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[{"robot_description": model["robot_description"]}]),
        Node(package="moveit_ros_move_group", executable="move_group", output="screen",
             additional_env=move_group_environment(),
             parameters=[model, {"allow_trajectory_execution": execution,
                                 "publish_robot_description_semantic": True,
                                 "publish_planning_scene": True}]),
        Node(package="rviz2", executable="rviz2", arguments=["-d", str(rviz)], parameters=[model],
             additional_env=rviz_environment()),
    ])
