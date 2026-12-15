"""Launch nav2_map_server, nav2_amcl, and nav2_lifecycle_manager for map-based localization."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    """Launch map_server + AMCL + Nav2 lifecycle manager against a saved factory map."""
    localization_share = get_package_share_directory("apex_localization")
    default_map = os.path.join(localization_share, "maps", "factory_map.yaml")
    amcl_params = os.path.join(localization_share, "config", "amcl.yaml")

    map_yaml = LaunchConfiguration("map")
    use_sim_time = LaunchConfiguration("use_sim_time")

    # 1. Serves the saved 2D occupancy grid (.yaml/.pgm) on /map (TRANSIENT_LOCAL).
    map_server = Node(
        package="nav2_map_server",
        executable="map_server",
        name="map_server",
        output="screen",
        parameters=[
            {
                "yaml_filename": map_yaml,
                "use_sim_time": use_sim_time,
            }
        ],
    )

    # 2. Particle-filter localization: publishes map -> odom TF & /particle_cloud.
    amcl = Node(
        package="nav2_amcl",
        executable="amcl",
        name="amcl",
        output="screen",
        parameters=[amcl_params, {"use_sim_time": use_sim_time}],
    )

    # 3. Automatically transitions Lifecycle Nodes (Unconfigured -> Inactive -> Active).
    lifecycle_manager = Node(
        package="nav2_lifecycle_manager",
        executable="lifecycle_manager",
        name="lifecycle_manager_localization",
        output="screen",
        parameters=[
            {
                "use_sim_time": use_sim_time,
                "autostart": True,
                "node_names": ["map_server", "amcl"],
            }
        ],
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "map",
                default_value=default_map,
                description="Absolute path to the saved 2D occupancy map YAML file.",
            ),
            DeclareLaunchArgument(
                "use_sim_time",
                default_value="true",
                description="Use Gazebo /clock simulation time.",
            ),
            map_server,
            amcl,
            lifecycle_manager,
        ]
    )
