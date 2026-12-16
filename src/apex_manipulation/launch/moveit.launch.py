"""Launch MoveIt 2 move_group and interactive MotionPlanning RViz2 for apex_moma."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description() -> LaunchDescription:
    """Build MoveIt 2 Jazzy move_group + RViz2 launch description."""
    description_share = get_package_share_directory("apex_description")
    manipulation_share = get_package_share_directory("apex_manipulation")

    urdf_xacro = os.path.join(description_share, "urdf", "apex_moma.urdf.xacro")
    rviz_config = os.path.join(manipulation_share, "rviz", "moveit.rviz")

    use_sim_time = LaunchConfiguration("use_sim_time")
    use_rviz = LaunchConfiguration("use_rviz")

    # Assemble all MoveIt 2 Jazzy parameters (URDF, SRDF, KDL IK, OMPL, joint limits, controllers).
    moveit_config = (
        MoveItConfigsBuilder("apex_moma", package_name="apex_manipulation")
        .robot_description(file_path=urdf_xacro)
        .robot_description_semantic(file_path="config/apex_moma.srdf")
        .robot_description_kinematics(file_path="config/kinematics.yaml")
        .joint_limits(file_path="config/joint_limits.yaml")
        .trajectory_execution(file_path="config/moveit_controllers.yaml")
        .planning_pipelines(default_planning_pipeline="ompl", pipelines=["ompl"])
        .planning_scene_monitor(
            publish_planning_scene=True,
            publish_geometry_updates=True,
            publish_state_updates=True,
            publish_transforms_updates=True,
            publish_robot_description=True,
            publish_robot_description_semantic=True,
        )
        .to_moveit_configs()
    )

    # Central MoveIt 2 server hosting OMPL planners, KDL IK, and the 3D collision Planning Scene.
    # Relaxed execution margins accommodate software-OpenGL RTF jitter on ARM64 VMs.
    move_group_node = Node(
        package="moveit_ros_move_group",
        executable="move_group",
        output="screen",
        parameters=[
            moveit_config.to_dict(),
            {
                "use_sim_time": use_sim_time,
                "trajectory_execution.allowed_execution_duration_scaling": 2.0,
                "trajectory_execution.allowed_goal_duration_margin": 1.0,
                "trajectory_execution.allowed_start_tolerance": 0.05,
            },
        ],
    )

    # RViz2 configured with MoveIt's interactive 3D MotionPlanning goal marker on tcp_link.
    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2_moveit",
        output="screen",
        arguments=["-d", rviz_config],
        parameters=[
            moveit_config.robot_description,
            moveit_config.robot_description_semantic,
            moveit_config.robot_description_kinematics,
            moveit_config.planning_pipelines,
            moveit_config.joint_limits,
            {"use_sim_time": use_sim_time},
        ],
        condition=IfCondition(use_rviz),
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "use_sim_time",
                default_value="true",
                description="Use Gazebo /clock simulation time.",
            ),
            DeclareLaunchArgument(
                "use_rviz",
                default_value="true",
                description="Launch RViz2 with the MoveIt 2 MotionPlanning interactive marker.",
            ),
            move_group_node,
            rviz_node,
        ]
    )
