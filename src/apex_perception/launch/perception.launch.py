"""Launch live 3D RGB-D tabletop object detection for apex_moma."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    """Launch object_detector_node backed by //core/perception."""
    use_sim_time = LaunchConfiguration("use_sim_time")

    # Live 5 Hz RGB-D tabletop detector: unprojects /camera/depth_image into arm_base_link,
    # strips the horizontal table via RANSAC, and clusters isolated workpieces above the surface.
    detector_node = Node(
        package="apex_perception",
        executable="object_detector_node",
        name="object_detector_node",
        output="screen",
        parameters=[
            {
                "use_sim_time": use_sim_time,
                "target_frame": "arm_base_link",
                "pixel_stride": 2,
                "min_depth_m": 0.25,
                "max_depth_m": 2.00,
                "voxel_leaf_m": 0.012,
                "plane_distance_threshold_m": 0.015,
                "cluster_tolerance_m": 0.045,
                "min_cluster_size": 10,
                "crop_min_x": 0.32,
                "crop_max_x": 0.95,
                "crop_min_y": -0.45,
                "crop_max_y": 0.45,
                "crop_min_z": 0.30,
                "crop_max_z": 0.72,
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
            detector_node,
        ]
    )
