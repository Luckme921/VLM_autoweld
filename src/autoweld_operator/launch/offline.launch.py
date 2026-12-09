"""Launch only the virtual CR5, RViz and the offline seam workbench on a local domain."""
from pathlib import Path
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, ExecuteProcess, IncludeLaunchDescription,
                            RegisterEventHandler, SetEnvironmentVariable)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    calibration = Path(get_package_share_directory('autoweld_calibration'))
    model = calibration/'launch/offline_moveit.launch.py'
    gui = Path(get_package_prefix('autoweld_operator'))/'lib/autoweld_operator/seam_workbench'
    window = ExecuteProcess(cmd=[str(gui),'--offline'],output='screen')
    return LaunchDescription([
        DeclareLaunchArgument('offline_domain', default_value='183'),
        SetEnvironmentVariable('ROS_LOCALHOST_ONLY','1'),
        SetEnvironmentVariable('ROS_DOMAIN_ID',LaunchConfiguration('offline_domain')),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(model)),
                                 launch_arguments={'rviz_config': str(calibration/'config/seam_review.rviz')}.items()),
        RegisterEventHandler(OnProcessExit(target_action=window,
                             on_exit=[EmitEvent(event=Shutdown(reason='工作台已关闭'))])),
        window,
    ])
