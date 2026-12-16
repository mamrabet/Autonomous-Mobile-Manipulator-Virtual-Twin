/**
 * @file object_detector_node.cpp
 * @brief Live ROS 2 3D tabletop object detector wrapping //core/perception.
 *
 * Pipeline (runs at camera depth rate ~5 Hz):
 *   1. Read /camera/camera_info (intrinsics K) + /camera/depth_image (32FC1 meters).
 *   2. Lookup live Eye-in-Hand TF: target_frame (arm_base_link) <- camera_optical_frame.
 *   3. Unproject valid depth pixels via PinholeCamera::unproject_to_frame().
 *   4. Crop to tabletop workspace box -> voxel downsample -> RANSAC tabletop plane removal.
 *   5. Keep points strictly above the fitted tabletop plane -> 3D Euclidean clustering.
 *   6. Publish largest workpiece PoseStamped (/perception/detected_object) + RViz2 Marker.
 */

#include <cmath>
#include <cstdint>
#include <cstring>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "core/math/quaternion.hpp"
#include "core/math/transform3d.hpp"
#include "core/math/vec3d.hpp"
#include "core/perception/pinhole_camera.hpp"
#include "core/perception/point_cloud_processor.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/camera_info.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "visualization_msgs/msg/marker.hpp"

namespace {

class ObjectDetectorNode : public rclcpp::Node {
 public:
  ObjectDetectorNode()
      : Node("object_detector_node"), tf_buffer_(get_clock()), tf_listener_(tf_buffer_) {
    target_frame_ = declare_parameter<std::string>("target_frame", "arm_base_link");
    pixel_stride_ = declare_parameter<int>("pixel_stride", 2);
    min_depth_m_ = declare_parameter<double>("min_depth_m", 0.25);
    max_depth_m_ = declare_parameter<double>("max_depth_m", 2.00);
    voxel_leaf_m_ = declare_parameter<double>("voxel_leaf_m", 0.012);
    plane_thresh_m_ = declare_parameter<double>("plane_distance_threshold_m", 0.015);
    cluster_tol_m_ = declare_parameter<double>("cluster_tolerance_m", 0.045);
    min_cluster_pts_ = declare_parameter<int>("min_cluster_size", 10);

    // Tabletop crop box expressed in arm_base_link (tabletop z_arm ~= 0.38 m, workpiece 0.38..0.48
    // m).
    crop_box_.min = apex::math::Vec3D{
        declare_parameter<double>("crop_min_x", 0.32),
        declare_parameter<double>("crop_min_y", -0.45),
        declare_parameter<double>("crop_min_z", 0.30),
    };
    crop_box_.max = apex::math::Vec3D{
        declare_parameter<double>("crop_max_x", 0.95),
        declare_parameter<double>("crop_max_y", 0.45),
        declare_parameter<double>("crop_max_z", 0.72),
    };

    camera_info_sub_ = create_subscription<sensor_msgs::msg::CameraInfo>(
        "/camera/camera_info", 10,
        [this](const sensor_msgs::msg::CameraInfo::SharedPtr msg) { on_camera_info(*msg); });

    depth_sub_ = create_subscription<sensor_msgs::msg::Image>(
        "/camera/depth_image", rclcpp::SensorDataQoS(),
        [this](const sensor_msgs::msg::Image::SharedPtr msg) { on_depth_image(*msg); });

    pose_pub_ =
        create_publisher<geometry_msgs::msg::PoseStamped>("/perception/detected_object", 10);
    marker_pub_ =
        create_publisher<visualization_msgs::msg::Marker>("/perception/object_marker", 10);

    RCLCPP_INFO(get_logger(),
                "ObjectDetectorNode started (target_frame='%s', waiting for /camera/depth_image).",
                target_frame_.c_str());
  }

 private:
  void on_camera_info(const sensor_msgs::msg::CameraInfo& msg) {
    if (msg.k[0] <= 0.0 || msg.k[4] <= 0.0) {
      return;
    }
    apex::perception::CameraIntrinsics intrinsics;
    intrinsics.fx = msg.k[0];
    intrinsics.fy = msg.k[4];
    intrinsics.cx = msg.k[2];
    intrinsics.cy = msg.k[5];
    intrinsics.width = static_cast<int>(msg.width);
    intrinsics.height = static_cast<int>(msg.height);
    camera_ = apex::perception::PinholeCamera(intrinsics);
  }

  void on_depth_image(const sensor_msgs::msg::Image& msg) {
    if (!camera_.has_value()) {
      return;
    }
    if (msg.encoding != "32FC1") {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                           "Unsupported depth encoding '%s' (expected '32FC1').",
                           msg.encoding.c_str());
      return;
    }

    const std::string optical_frame =
        msg.header.frame_id.empty() ? "camera_optical_frame" : msg.header.frame_id;

    geometry_msgs::msg::TransformStamped tf_msg;
    try {
      tf_msg = tf_buffer_.lookupTransform(target_frame_, optical_frame, tf2::TimePointZero);
    } catch (const tf2::TransformException& ex) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000, "Waiting for TF %s <- %s: %s",
                           target_frame_.c_str(), optical_frame.c_str(), ex.what());
      return;
    }

    const apex::math::Transform3D t_target_cam(
        apex::math::Vec3D{tf_msg.transform.translation.x, tf_msg.transform.translation.y,
                          tf_msg.transform.translation.z},
        apex::math::Quaternion(tf_msg.transform.rotation.w, tf_msg.transform.rotation.x,
                               tf_msg.transform.rotation.y, tf_msg.transform.rotation.z));

    // 1. Back-project valid depth pixels directly into arm_base_link.
    const int width = static_cast<int>(msg.width);
    const int height = static_cast<int>(msg.height);
    const int stride = std::max(1, pixel_stride_);

    std::vector<apex::math::Vec3D> raw_points;
    raw_points.reserve(static_cast<std::size_t>((width / stride) * (height / stride)));

    for (int v = 0; v < height; v += stride) {
      const std::uint8_t* row_ptr = msg.data.data() + static_cast<std::size_t>(v) * msg.step;
      for (int u = 0; u < width; u += stride) {
        float depth_f = 0.0F;
        std::memcpy(&depth_f, row_ptr + static_cast<std::size_t>(u) * sizeof(float), sizeof(float));
        const double depth = static_cast<double>(depth_f);
        if (!std::isfinite(depth) || depth < min_depth_m_ || depth > max_depth_m_) {
          continue;
        }
        const auto p_arm = camera_->unproject_to_frame(static_cast<double>(u),
                                                       static_cast<double>(v), depth, t_target_cam);
        if (p_arm.has_value()) {
          raw_points.push_back(*p_arm);
        }
      }
    }

    // 2. Crop to tabletop workspace and voxel-downsample for real-time speed.
    const auto cropped = apex::perception::crop_box(raw_points, crop_box_);
    const auto downsampled = apex::perception::voxel_downsample(cropped, voxel_leaf_m_);
    if (downsampled.size() < 30U) {
      return;
    }

    // 3. Fit dominant tabletop plane with RANSAC and keep ONLY points strictly above the plane.
    apex::perception::RansacPlaneConfig ransac_cfg;
    ransac_cfg.max_iterations = 250;
    ransac_cfg.distance_threshold = plane_thresh_m_;
    ransac_cfg.seed = 42;

    const auto plane = apex::perception::fit_plane_ransac(downsampled, ransac_cfg);
    if (!plane.has_value() || plane->normal.z < 0.85) {
      return;  // Dominant plane is not a horizontal tabletop.
    }

    std::vector<apex::math::Vec3D> above_table;
    above_table.reserve(downsampled.size());
    for (const apex::math::Vec3D& p : downsampled) {
      const double signed_height = plane->normal.dot(p) + plane->d;
      if (signed_height > plane_thresh_m_) {
        above_table.push_back(p);
      }
    }

    // 4. Segment isolated tabletop workpieces via 3D Euclidean clustering.
    apex::perception::ClusterConfig cluster_cfg;
    cluster_cfg.tolerance = cluster_tol_m_;
    cluster_cfg.min_cluster_size = static_cast<std::size_t>(std::max(1, min_cluster_pts_));
    const auto clusters = apex::perception::extract_clusters(above_table, cluster_cfg);
    if (clusters.empty()) {
      return;
    }

    const apex::perception::ObjectCluster& target = clusters.front();
    const apex::math::Vec3D extents = target.bbox.extents();

    const double grasp_x = 0.5 * (target.bbox.min.x + target.bbox.max.x);
    const double grasp_y = target.centroid.y;
    const double grasp_z = 0.5 * (target.bbox.min.z + target.bbox.max.z);

    geometry_msgs::msg::PoseStamped pose_msg;
    pose_msg.header.stamp = msg.header.stamp;
    pose_msg.header.frame_id = target_frame_;
    pose_msg.pose.position.x = grasp_x;
    pose_msg.pose.position.y = grasp_y;
    pose_msg.pose.position.z = grasp_z;
    pose_msg.pose.orientation.w = 1.0;
    pose_pub_->publish(pose_msg);

    // Publish RViz2 translucent green bounding-box marker for live visual verification.
    visualization_msgs::msg::Marker marker;
    marker.header = pose_msg.header;
    marker.ns = "detected_workpiece";
    marker.id = 0;
    marker.type = visualization_msgs::msg::Marker::CUBE;
    marker.action = visualization_msgs::msg::Marker::ADD;
    marker.pose = pose_msg.pose;
    marker.scale.x = std::max(0.04, extents.x);
    marker.scale.y = std::max(0.04, extents.y);
    marker.scale.z = std::max(0.04, extents.z);
    marker.color.r = 0.10F;
    marker.color.g = 0.92F;
    marker.color.b = 0.30F;
    marker.color.a = 0.65F;
    marker_pub_->publish(marker);

    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000,
                         "Detected workpiece (%zu pts, table_z=%.3f m) at %s: (%.3f, %.3f, %.3f) m",
                         target.points.size(), -plane->d, target_frame_.c_str(), grasp_x, grasp_y,
                         grasp_z);
  }

  std::string target_frame_;
  int pixel_stride_{2};
  double min_depth_m_{0.25};
  double max_depth_m_{2.00};
  double voxel_leaf_m_{0.012};
  double plane_thresh_m_{0.015};
  double cluster_tol_m_{0.045};
  int min_cluster_pts_{10};
  apex::perception::BoundingBox3D crop_box_{};

  std::optional<apex::perception::PinholeCamera> camera_;
  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;

  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr camera_info_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr depth_sub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pose_pub_;
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr marker_pub_;
};

}  // namespace

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ObjectDetectorNode>());
  rclcpp::shutdown();
  return 0;
}
