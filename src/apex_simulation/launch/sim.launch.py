"""Launch Gazebo Harmonic factory world, apex_moma robot, ros2_control, bridge, and RViz2."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    RegisterEventHandler,
)
from launch.conditions import IfCondition, UnlessCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description() -> LaunchDescription:
    """Build the full Gazebo Harmonic + ros2_control simulation launch description."""
    description_share = get_package_share_directory("apex_description")
    control_share = get_package_share_directory("apex_control")
    localization_share = get_package_share_directory("apex_localization")
    simulation_share = get_package_share_directory("apex_simulation")
    ros_gz_sim_share = get_package_share_directory("ros_gz_sim")

    # Resolve all package-relative asset paths (no hardcoded machine paths).
    xacro_file = os.path.join(description_share, "urdf", "apex_moma.urdf.xacro")
    controllers_yaml = os.path.join(control_share, "config", "controllers.yaml")
    ekf_yaml = os.path.join(localization_share, "config", "ekf.yaml")
    world_file = os.path.join(simulation_share, "worlds", "factory.sdf")
    bridge_config = os.path.join(simulation_share, "config", "gz_bridge.yaml")
    rviz_config = os.path.join(simulation_share, "rviz", "sim.rviz")
    gz_sim_launch = os.path.join(ros_gz_sim_share, "launch", "gz_sim.launch.py")

    headless = LaunchConfiguration("headless")
    use_rviz = LaunchConfiguration("use_rviz")
    enable_camera = LaunchConfiguration("enable_camera")
    spawn_x = LaunchConfiguration("spawn_x")
    spawn_y = LaunchConfiguration("spawn_y")
    spawn_yaw = LaunchConfiguration("spawn_yaw")

    # Expand Xacro with simulation plugins & ros2_control enabled.
    # ParameterValue(..., value_type=str) prevents ROS 2 from parsing XML as YAML.
    robot_description = ParameterValue(
        Command(
            [
                "xacro ",
                xacro_file,
                " use_sim:=true enable_camera:=",
                enable_camera,
                " controllers_yaml:=",
                controllers_yaml,
            ]
        ),
        value_type=str,
    )

    # 1a. Gazebo Harmonic with GUI (-r = start simulation running/unpaused immediately).
    gz_sim_gui = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(gz_sim_launch),
        launch_arguments={"gz_args": f"-r {world_file}"}.items(),
        condition=UnlessCondition(headless),
    )

    # 1b. Gazebo Harmonic headless server (-s = server only, useful if VM OpenGL lags).
    gz_sim_headless = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(gz_sim_launch),
        launch_arguments={"gz_args": f"-s -r {world_file}"}.items(),
        condition=IfCondition(headless),
    )

    # 2. Publish /robot_description and /tf_static using Gazebo's simulated /clock.
    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[
            {
                "robot_description": robot_description,
                "use_sim_time": True,
            }
        ],
        output="screen",
    )

    # 3. Spawn apex_moma into Gazebo slightly above the floor (z = 0.05 m) so wheels settle cleanly.
    spawn_robot = Node(
        package="ros_gz_sim",
        executable="create",
        arguments=[
            "-name",
            "apex_moma",
            "-topic",
            "robot_description",
            "-x",
            spawn_x,
            "-y",
            spawn_y,
            "-z",
            "0.05",
            "-Y",
            spawn_yaw,
        ],
        output="screen",
    )

    # 4. Bridge Gazebo Harmonic transport topics (/clock, /scan, /imu/data, /camera/*) to ROS 2.
    #    Keep use_sim_time unset here since this node is the source of /clock!
    gz_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        parameters=[{"config_file": bridge_config}],
        output="screen",
    )

    # 5a. Spawn joint_state_broadcaster (publishes /joint_states from Gazebo wheel encoders).
    joint_state_broadcaster_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "joint_state_broadcaster",
            "--controller-manager",
            "/controller_manager",
            "--controller-manager-timeout",
            "30",
        ],
        output="screen",
    )

    # 5b. Spawn diff_drive_controller (handles /diff_drive_controller/cmd_vel & odom TF).
    diff_drive_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "diff_drive_controller",
            "--controller-manager",
            "/controller_manager",
            "--controller-manager-timeout",
            "30",
        ],
        output="screen",
    )

    # 5c. Spawn arm_controller (6-DOF JointTrajectoryController for MoveIt 2 & IK demos).
    arm_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "arm_controller",
            "--controller-manager",
            "/controller_manager",
            "--controller-manager-timeout",
            "30",
        ],
        output="screen",
    )

    # 5d. Spawn gripper_controller (parallel-jaw JointTrajectoryController).
    gripper_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "gripper_controller",
            "--controller-manager",
            "/controller_manager",
            "--controller-manager-timeout",
            "30",
        ],
        output="screen",
    )

    # Event-chain controller startup: spawn_robot -> joint_state_broadcaster
    # -> diff_drive_controller -> arm_controller & gripper_controller
    # This avoids startup race conditions before gz_ros2_control registers /controller_manager.
    load_joint_state_broadcaster = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=spawn_robot,
            on_exit=[joint_state_broadcaster_spawner],
        )
    )

    load_diff_drive_controller = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=joint_state_broadcaster_spawner,
            on_exit=[diff_drive_controller_spawner],
        )
    )

    load_arm_controller = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=diff_drive_controller_spawner,
            on_exit=[arm_controller_spawner],
        )
    )

    load_gripper_controller = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=arm_controller_spawner,
            on_exit=[gripper_controller_spawner],
        )
    )

    # 6. robot_localization EKF: fuses wheel odometry + IMU to publish odom -> base_footprint TF.
    ekf_node = Node(
        package="robot_localization",
        executable="ekf_node",
        name="ekf_filter_node",
        output="screen",
        parameters=[ekf_yaml, {"use_sim_time": True}],
    )

    # 7. Optional RViz2 visualization synced to Gazebo's /clock (shows robot, TF, /scan, /map).
    rviz2 = Node(
        package="rviz2",
        executable="rviz2",
        arguments=["-d", rviz_config],
        parameters=[{"use_sim_time": True}],
        condition=IfCondition(use_rviz),
        output="screen",
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "headless",
                default_value="false",
                description="Run Gazebo Harmonic server-only (-s -r) without its 3D GUI.",
            ),
            DeclareLaunchArgument(
                "use_rviz",
                default_value="true",
                description="Launch RViz2 pre-configured for simulation (odom frame + /scan).",
            ),
            DeclareLaunchArgument(
                "enable_camera",
                default_value="false",
                description="Enable RGB-D camera rendering (turn on in Phase 5 perception).",
            ),
            DeclareLaunchArgument(
                "spawn_x",
                default_value="0.0",
                description="Initial robot spawn X position [m] in Gazebo world.",
            ),
            DeclareLaunchArgument(
                "spawn_y",
                default_value="0.0",
                description="Initial robot spawn Y position [m] in Gazebo world.",
            ),
            DeclareLaunchArgument(
                "spawn_yaw",
                default_value="0.0",
                description="Initial robot spawn yaw [rad] in Gazebo world.",
            ),
            gz_sim_gui,
            gz_sim_headless,
            robot_state_publisher,
            gz_bridge,
            ekf_node,
            spawn_robot,
            load_joint_state_broadcaster,
            load_diff_drive_controller,
            load_arm_controller,
            load_gripper_controller,
            rviz2,
        ]
    )
