"""Launch BehaviorTree.CPP whole-body mission executive, fault injector, and 3D perception."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    """Launch fault_injector_node, object_detector_node, and BehaviorTree mission executive."""
    autonomy_share = get_package_share_directory("apex_autonomy")
    perception_share = get_package_share_directory("apex_perception")

    use_sim_time = LaunchConfiguration("use_sim_time")
    mission_mode = LaunchConfiguration("mission_mode")

    kitting_tree = os.path.join(autonomy_share, "trees", "kitting_mission.xml")
    station_tree = os.path.join(autonomy_share, "trees", "station_fault_demo.xml")

    # Select full factory kitting (with Nav2) or standalone workstation pick/fault recovery tree.
    selected_tree = PythonExpression(
        [
            f"'{station_tree}' if '",
            mission_mode,
            f"' == 'station_demo' else '{kitting_tree}'",
        ]
    )

    # 1. Start live 3D RGB-D tabletop object detector (/perception/detected_object).
    perception_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(perception_share, "launch", "perception.launch.py")
        ),
        launch_arguments={"use_sim_time": use_sim_time}.items(),
    )

    # 2. Simulated battery state publisher + on-demand fault injection services.
    fault_injector = Node(
        package="apex_autonomy",
        executable="fault_injector_node",
        name="fault_injector_node",
        output="screen",
        parameters=[
            {
                "use_sim_time": use_sim_time,
                "initial_battery_pct": 100.0,
                "drain_rate_pct_per_sec": 0.05,
            }
        ],
    )

    # 3. BehaviorTree.CPP v4 executive orchestrating docking, perception, grasp, and recovery.
    mission_executive = Node(
        package="apex_autonomy",
        executable="mission_executive_node",
        name="mission_executive_node",
        output="screen",
        parameters=[
            {
                "use_sim_time": use_sim_time,
                "tree_file": selected_tree,
            }
        ],
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "use_sim_time",
                default_value="true",
                description="Use Gazebo /clock simulation time.",
            ),
            DeclareLaunchArgument(
                "mission_mode",
                default_value="full_kitting",
                description="BT mode: 'full_kitting' (Nav2 + Vision Pick + Transport) or"
                "'station_demo' (workstation pick & fault recovery).",
            ),
            perception_launch,
            fault_injector,
            mission_executive,
        ]
    )
