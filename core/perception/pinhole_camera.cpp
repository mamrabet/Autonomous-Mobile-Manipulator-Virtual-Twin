#include "core/perception/pinhole_camera.hpp"

#include <algorithm>
#include <cmath>

namespace apex::perception {

CameraIntrinsics CameraIntrinsics::from_hfov(int width, int height, double hfov_rad) noexcept {
  // Ideal square-pixel focal length derived from half-width / tan(HFOV / 2).
  const int safe_w = std::max(1, width);
  const int safe_h = std::max(1, height);
  const double safe_fov = std::clamp(hfov_rad, 1e-3, 3.13);
  const double focal = (0.5 * static_cast<double>(safe_w)) / std::tan(0.5 * safe_fov);

  return CameraIntrinsics{
      .fx = focal,
      .fy = focal,
      .cx = 0.5 * static_cast<double>(safe_w),
      .cy = 0.5 * static_cast<double>(safe_h),
      .width = safe_w,
      .height = safe_h,
  };
}

PinholeCamera::PinholeCamera(const CameraIntrinsics& intrinsics) noexcept
    : intrinsics_(intrinsics) {
  intrinsics_.fx = std::max(1e-6, intrinsics_.fx);
  intrinsics_.fy = std::max(1e-6, intrinsics_.fy);
  intrinsics_.width = std::max(1, intrinsics_.width);
  intrinsics_.height = std::max(1, intrinsics_.height);
}

std::optional<Pixel2D> PinholeCamera::project(const math::Vec3D& point_cam) const noexcept {
  // Reject points behind or on the optical plane (z <= 0) to prevent inverted projections.
  if (!std::isfinite(point_cam.x) || !std::isfinite(point_cam.y) || !std::isfinite(point_cam.z) ||
      point_cam.z <= 1e-6) {
    return std::nullopt;
  }
  // Perspective division: u = fx * (X/Z) + cx, v = fy * (Y/Z) + cy.
  const double u = intrinsics_.fx * (point_cam.x / point_cam.z) + intrinsics_.cx;
  const double v = intrinsics_.fy * (point_cam.y / point_cam.z) + intrinsics_.cy;
  return Pixel2D{u, v};
}

std::optional<math::Vec3D> PinholeCamera::unproject(double u, double v,
                                                    double depth_m) const noexcept {
  if (!std::isfinite(u) || !std::isfinite(v) || !std::isfinite(depth_m) || depth_m <= 0.0) {
    return std::nullopt;
  }
  // Inverse pinhole model: recover metric (X_c, Y_c, Z_c) in camera_optical_frame.
  const double x = ((u - intrinsics_.cx) * depth_m) / intrinsics_.fx;
  const double y = ((v - intrinsics_.cy) * depth_m) / intrinsics_.fy;
  return math::Vec3D{x, y, depth_m};
}

std::optional<math::Vec3D> PinholeCamera::unproject_to_frame(
    double u, double v, double depth_m, const math::Transform3D& t_target_cam) const noexcept {
  // Unproject into optical frame, then apply rigid hand-eye extrinsic T_target_cam.
  const std::optional<math::Vec3D> p_cam = unproject(u, v, depth_m);
  if (!p_cam.has_value()) {
    return std::nullopt;
  }
  return t_target_cam.apply(*p_cam);
}

}  // namespace apex::perception
