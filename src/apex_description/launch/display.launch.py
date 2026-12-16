"""Launch robot_state_publisher, joint_state_publisher_gui, and RViz2 for apex_moma."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description() -> LaunchDescription:
    """Build the launch description for visualizing the apex_moma URDF in RViz2."""
    pkg_share = get_package_share_directory("apex_description")
    xacro_file = os.path.join(pkg_share, "urdf", "apex_moma.urdf.xacro")
    rviz_config = os.path.join(pkg_share, "rviz", "view_robot.rviz")

    # Expand Xacro with use_sim:=false (default) so URDF inspection works without Gazebo.
    robot_description = ParameterValue(Command(["xacro ", xacro_file]), value_type=str)

    # Load saved RViz2 layout when available, falling back to a blank RViz2 window.
    rviz_args = ["-d", rviz_config] if os.path.exists(rviz_config) else []

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "use_gui",
                default_value="true",
                description="Launch joint_state_publisher_gui sliders for manual joint testing.",
            ),
            # Publishes /robot_description and computes static/dynamic TF frames from /joint_states.
            Node(
                package="robot_state_publisher",
                executable="robot_state_publisher",
                name="robot_state_publisher",
                parameters=[{"robot_description": robot_description}],
            ),
            # Interactive sliders for manually sweeping every wheel, arm, and gripper joint.
            Node(
                package="joint_state_publisher_gui",
                executable="joint_state_publisher_gui",
                name="joint_state_publisher_gui",
                condition=IfCondition(LaunchConfiguration("use_gui")),
            ),
            Node(
                package="rviz2",
                executable="rviz2",
                name="rviz2",
                arguments=rviz_args,
                output="screen",
            ),
        ]
    )
