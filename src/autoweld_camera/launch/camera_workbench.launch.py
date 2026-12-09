"""Start only the SDK PLY workbench; camera capture remains operator-triggered."""

from pathlib import Path

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    default_config = str(Path(get_package_share_directory("autoweld_camera")) /
                         "config/mecheye_profiles.yaml")
    workbench = str(Path(get_package_prefix("autoweld_camera")) /
                    "lib/autoweld_camera/camera_workbench")
    return LaunchDescription([
        DeclareLaunchArgument("profile", default_value="handeye"),
        DeclareLaunchArgument("config", default_value=default_config),
        ExecuteProcess(cmd=[workbench, "--profile", LaunchConfiguration("profile"),
                            "--config", LaunchConfiguration("config")], output="screen"),
    ])
