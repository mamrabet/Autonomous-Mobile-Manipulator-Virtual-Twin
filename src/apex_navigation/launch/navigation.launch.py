"""Launch AMCL localization and the full ROS 2 Jazzy Nav2 stack with our custom A* plugin."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetParameter


def generate_launch_description() -> LaunchDescription:
    """Launch map_server + AMCL (via apex_localization) and Nav2 navigation servers."""
    localization_share = get_package_share_directory("apex_localization")
    navigation_share = get_package_share_directory("apex_navigation")

    default_map = os.path.join(localization_share, "maps", "factory_map.yaml")
    default_params = os.path.join(navigation_share, "config", "nav2_params.yaml")

    map_yaml = LaunchConfiguration("map")
    params_file = LaunchConfiguration("params_file")
    use_sim_time = LaunchConfiguration("use_sim_time")

    # 1. Localization stack: map_server + AMCL + lifecycle_manager_localization.
    amcl_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(localization_share, "launch", "amcl.launch.py")),
        launch_arguments={
            "map": map_yaml,
            "use_sim_time": use_sim_time,
        }.items(),
    )

    # 2. Nav2 navigation servers (all use sim time + TwistStamped
    # -> /diff_drive_controller/cmd_vel).
    nav2_lifecycle_nodes = [
        "controller_server",
        "planner_server",
        "behavior_server",
        "bt_navigator",
        "velocity_smoother",
    ]

    nav2_group = GroupAction(
        actions=[
            # Propagate use_sim_time to every Nav2 server inside this launch group.
            SetParameter("use_sim_time", use_sim_time),
            # Local trajectory controller (20 Hz Regulated Pure Pursuit) -> cmd_vel_nav.
            Node(
                package="nav2_controller",
                executable="controller_server",
                name="controller_server",
                output="screen",
                parameters=[params_file],
                remappings=[("cmd_vel", "cmd_vel_nav")],
            ),
            # Global path planner hosting our custom C++20 AStarNav2Planner pluginlib plugin.
            Node(
                package="nav2_planner",
                executable="planner_server",
                name="planner_server",
                output="screen",
                parameters=[params_file],
            ),
            # Recovery behaviors (Spin, BackUp, Wait) triggered by bt_navigator if blocked.
            Node(
                package="nav2_behaviors",
                executable="behavior_server",
                name="behavior_server",
                output="screen",
                parameters=[params_file],
                remappings=[("cmd_vel", "cmd_vel_nav")],
            ),
            # Behavior Tree mission coordinator listening for /goal_pose & /navigate_to_pose.
            Node(
                package="nav2_bt_navigator",
                executable="bt_navigator",
                name="bt_navigator",
                output="screen",
                parameters=[params_file],
            ),
            # Smooths TwistStamped velocities and routes directly to diff_drive_controller.
            Node(
                package="nav2_velocity_smoother",
                executable="velocity_smoother",
                name="velocity_smoother",
                output="screen",
                parameters=[params_file],
                remappings=[
                    ("cmd_vel", "cmd_vel_nav"),
                    ("cmd_vel_smoothed", "/diff_drive_controller/cmd_vel"),
                ],
            ),
            # Transitions all 5 Nav2 servers cleanly through configure -> activate in order.
            Node(
                package="nav2_lifecycle_manager",
                executable="lifecycle_manager",
                name="lifecycle_manager_navigation",
                output="screen",
                parameters=[
                    {
                        "use_sim_time": use_sim_time,
                        "autostart": True,
                        "node_names": nav2_lifecycle_nodes,
                    }
                ],
            ),
        ]
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "map",
                default_value=default_map,
                description="Absolute path to the saved 2D occupancy map YAML file.",
            ),
            DeclareLaunchArgument(
                "params_file",
                default_value=default_params,
                description="Absolute path to the Nav2 parameters YAML file.",
            ),
            DeclareLaunchArgument(
                "use_sim_time",
                default_value="true",
                description="Use Gazebo /clock simulation time.",
            ),
            amcl_launch,
            nav2_group,
        ]
    )
