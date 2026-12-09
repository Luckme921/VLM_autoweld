"""Launch the explicit-request camera service; no capture on startup."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from pathlib import Path


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("profile", default_value="handeye"),
        DeclareLaunchArgument("output_root", default_value=str(Path.home() / "pointdata")),
        DeclareLaunchArgument("roi_file", default_value=""),
        Node(package="autoweld_camera", executable="camera_node", name="autoweld_camera",
             output="screen", parameters=[{
                 "profile": LaunchConfiguration("profile"),
                 "output_root": LaunchConfiguration("output_root"),
                 "roi_file": LaunchConfiguration("roi_file"),
             }]),
    ])
