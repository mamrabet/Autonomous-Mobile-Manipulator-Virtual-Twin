"""Launch slam_toolbox (online async) to build a 2D occupancy map of the factory floor."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description() -> LaunchDescription:
    """Launch slam_toolbox using apex_localization's tuned mapping parameters."""
    localization_share = get_package_share_directory("apex_localization")
    slam_toolbox_share = get_package_share_directory("slam_toolbox")

    slam_params = os.path.join(localization_share, "config", "slam_toolbox.yaml")
    slam_launch = os.path.join(slam_toolbox_share, "launch", "online_async_launch.py")

    use_sim_time = LaunchConfiguration("use_sim_time")

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "use_sim_time",
                default_value="true",
                description="Use Gazebo /clock simulation time.",
            ),
            # Delegate to slam_toolbox's official launch file so Jazzy's LifecycleNode
            # transitions (Unconfigured -> Inactive -> Active) are managed automatically.
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(slam_launch),
                launch_arguments={
                    "slam_params_file": slam_params,
                    "use_sim_time": use_sim_time,
                }.items(),
            ),
        ]
    )
