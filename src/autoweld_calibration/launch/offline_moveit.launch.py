"""Offline-only CR5 planning model with a YAML-derived welding_tcp.

No DOBOT driver, controller manager, hardware interface, or execution server is launched.
"""

from pathlib import Path
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder

from autoweld_calibration.tcp import load_calibration, xacro_mappings


def generate_launch_description():
    share = Path(get_package_share_directory("autoweld_calibration"))
    config = load_calibration(share / "config/calibration.yaml")
    mappings = xacro_mappings(config)
    overlay = share / "urdf/cr5_welding_tcp.urdf.xacro"
    moveit_config = (
        MoveItConfigsBuilder("cr5_robot", package_name="cr5_moveit")
        .robot_description(file_path=str(overlay), mappings=mappings)
        .to_moveit_configs()
    )

    # The same derived semantic description is given to move_group and RViz.
    semantic = ET.fromstring(moveit_config.robot_description_semantic["robot_description_semantic"])
    chain = semantic.find("./group[@name='cr5_group']/chain")
    if chain is None or chain.get("tip_link") != mappings["tcp_parent"]:
        raise ValueError("unexpected vendor cr5_group tip; overlay must be reviewed")
    chain.set("tip_link", mappings["tcp_child"])
    moveit_config.robot_description_semantic = {
        "robot_description_semantic": ET.tostring(semantic, encoding="unicode")
    }

    parameters = moveit_config.to_dict()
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
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            parameters=[moveit_config.robot_description],
            output="screen",
        ),
        Node(
            package="joint_state_publisher",
            executable="joint_state_publisher",
            parameters=[moveit_config.robot_description],
            output="screen",
        ),
        Node(
            package="moveit_ros_move_group",
            executable="move_group",
            parameters=[parameters],
            output="screen",
        ),
        Node(
            package="rviz2",
            executable="rviz2",
            arguments=["-d", str(Path(get_package_share_directory("cr5_moveit")) / "config/moveit.rviz")],
            parameters=[moveit_config.robot_description, moveit_config.robot_description_semantic,
                        moveit_config.robot_description_kinematics],
            condition=IfCondition(LaunchConfiguration("use_rviz")),
            output="screen",
        ),
    ])
