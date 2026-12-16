/**
 * @file pinhole_camera.hpp
 * @brief Pinhole camera intrinsic model for 3D projection and RGB-D depth back-projection.
 *
 * Follows ROS 2 / OpenCV optical frame conventions (REP-103):
 *   +X = Right, +Y = Down, +Z = Forward (out of lens).
 */

#ifndef APEX_CORE_PERCEPTION_PINHOLE_CAMERA_HPP_
#define APEX_CORE_PERCEPTION_PINHOLE_CAMERA_HPP_

#include <optional>

#include "core/math/transform3d.hpp"
#include "core/math/vec3d.hpp"

namespace apex::perception {

/**
 * @brief 2D image pixel coordinate (column u, row v).
 */
struct Pixel2D {
  double u{0.0};  ///< Horizontal pixel coordinate (+right).
  double v{0.0};  ///< Vertical pixel coordinate (+down).
};

/**
 * @brief Pinhole camera intrinsic matrix K parameters.
 */
struct CameraIntrinsics {
  double fx{277.128};  ///< Horizontal focal length [px].
  double fy{277.128};  ///< Vertical focal length [px].
  double cx{160.0};    ///< Principal point X [px].
  double cy{120.0};    ///< Principal point Y [px].
  int width{320};      ///< Image width [px].
  int height{240};     ///< Image height [px].

  /**
   * @brief Builds ideal square-pixel intrinsics from resolution and horizontal FOV [rad].
   */
  [[nodiscard]] static CameraIntrinsics from_hfov(int width, int height, double hfov_rad) noexcept;
};

/**
 * @brief Pinhole camera geometry helper supporting projection, depth unprojection, and extrinsics.
 */
class PinholeCamera {
 public:
  /// @brief Constructs a pinhole camera model and sanitizes focal lengths / dimensions.
  explicit PinholeCamera(const CameraIntrinsics& intrinsics) noexcept;

  /// @brief Returns the sanitized intrinsic parameters.
  [[nodiscard]] const CameraIntrinsics& intrinsics() const noexcept { return intrinsics_; }

  /**
   * @brief Projects a 3D point in `camera_optical_frame` onto the 2D image plane.
   *
   * Returns std::nullopt if the point lies behind or on the camera plane (z <= 1e-6).
   */
  [[nodiscard]] std::optional<Pixel2D> project(const math::Vec3D& point_cam) const noexcept;

  /**
   * @brief Back-projects a pixel (u, v) and metric depth Z_c [m] into `camera_optical_frame`.
   *
   * Returns std::nullopt if depth_m <= 0 or non-finite.
   */
  [[nodiscard]] std::optional<math::Vec3D> unproject(double u, double v,
                                                     double depth_m) const noexcept;

  /**
   * @brief Back-projects a pixel + depth and transforms it into a target frame (e.g.,
   * arm_base_link) via the extrinsic transform T_target_cam.
   */
  [[nodiscard]] std::optional<math::Vec3D> unproject_to_frame(
      double u, double v, double depth_m, const math::Transform3D& t_target_cam) const noexcept;

 private:
  CameraIntrinsics intrinsics_{};
};

}  // namespace apex::perception

#endif  // APEX_CORE_PERCEPTION_PINHOLE_CAMERA_HPP_
