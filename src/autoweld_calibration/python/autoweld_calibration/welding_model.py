"""Build the same calibrated TCP model for the offline and live MoveIt launches."""
import os
from pathlib import Path
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from moveit_configs_utils import MoveItConfigsBuilder

from .tcp import load_calibration, xacro_mappings


def _keep_callback_library(package, name):
    """In 2.5.10 callback groups can outlive the plugin that owns their vtables."""
    library = (Path(get_package_prefix(package)) / "lib" / name).resolve()
    if library.name != name + ".2.5.10" or not library.is_file():
        return {}
    previous = os.environ.get("LD_PRELOAD")
    return {"LD_PRELOAD": str(library) + (":" + previous if previous else "")}


def move_group_environment():
    return _keep_callback_library("moveit_ros_move_group", "libmoveit_move_group_default_capabilities.so")


def rviz_environment():
    return _keep_callback_library("moveit_ros_visualization", "libmoveit_rviz_plugin_render_tools.so")


def welding_model():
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
    return parameters
