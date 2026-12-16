#include <gtest/gtest.h>

#include <cmath>
#include <numbers>
#include <vector>

#include "core/math/quaternion.hpp"
#include "core/math/transform3d.hpp"
#include "core/math/vec3d.hpp"
#include "core/perception/pinhole_camera.hpp"
#include "core/perception/point_cloud_processor.hpp"

namespace apex::perception {
namespace {

constexpr double kEps = 1e-6;

TEST(PinholeCameraTest, ProjectAndUnprojectRoundTripMatchesExactPoint) {
  const CameraIntrinsics K = CameraIntrinsics::from_hfov(320, 240, std::numbers::pi / 3.0);
  const PinholeCamera cam(K);

  const math::Vec3D p_cam{0.25, -0.15, 1.20};
  const auto px = cam.project(p_cam);
  ASSERT_TRUE(px.has_value());

  const auto recovered = cam.unproject(px->u, px->v, p_cam.z);
  ASSERT_TRUE(recovered.has_value());
  EXPECT_TRUE(recovered->is_approx(p_cam, kEps));

  // Reject points behind the lens or non-positive depth.
  EXPECT_FALSE(cam.project(math::Vec3D{0.1, 0.1, -0.5}).has_value());
  EXPECT_FALSE(cam.unproject(160.0, 120.0, 0.0).has_value());
}

TEST(PinholeCameraTest, UnprojectToArmFrameAppliesOpticalExtrinsic) {
  const CameraIntrinsics K = CameraIntrinsics::from_hfov(320, 240, std::numbers::pi / 3.0);
  const PinholeCamera cam(K);

  // REP-103 camera_link -> camera_optical_frame: rpy = (-pi/2, 0, -pi/2).
  // A point 1.0 m straight ahead along optical +Z sits at (+1.0, 0, 0) in camera_link!
  const math::Transform3D t_arm_opt = math::Transform3D::from_translation_rpy(
      math::Vec3D{0.20, 0.0, 0.50},
      math::EulerRpy{-0.5 * std::numbers::pi, 0.0, -0.5 * std::numbers::pi});

  const auto p_arm = cam.unproject_to_frame(K.cx, K.cy, 1.0, t_arm_opt);
  ASSERT_TRUE(p_arm.has_value());
  EXPECT_NEAR(p_arm->x, 1.20, kEps);
  EXPECT_NEAR(p_arm->y, 0.00, kEps);
  EXPECT_NEAR(p_arm->z, 0.50, kEps);
}

TEST(PointCloudProcessorTest, CropBoxAndVoxelDownsampleWorkCleanly) {
  const std::vector<math::Vec3D> cloud{
      {0.50, 0.00, 0.40},
      {0.505, 0.002, 0.402},  // Same 0.02 m voxel as first point.
      {2.50, 0.00, 0.40},     // Outside crop box.
      {0.60, 0.10, 0.45},
  };

  const auto cropped = crop_box(cloud, BoundingBox3D{{0.2, -0.5, 0.0}, {1.0, 0.5, 1.0}});
  ASSERT_EQ(cropped.size(), 3U);

  const auto down = voxel_downsample(cropped, 0.02);
  ASSERT_EQ(down.size(), 2U);
}

TEST(PointCloudProcessorTest, RansacFitsDominantTabletopAndSeparatesObjects) {
  std::vector<math::Vec3D> scene;

  // 1. Flat tabletop plane at z = 0.38 m (25 x 25 = 625 points).
  for (int ix = 0; ix < 25; ++ix) {
    for (int iy = 0; iy < 25; ++iy) {
      scene.push_back(math::Vec3D{0.35 + 0.02 * ix, -0.25 + 0.02 * iy, 0.38});
    }
  }

  // 2. Workpiece A centered at (0.60, 0.10, 0.44) (3x3x3 = 27 points).
  for (int ix = -1; ix <= 1; ++ix) {
    for (int iy = -1; iy <= 1; ++iy) {
      for (int iz = 0; iz <= 2; ++iz) {
        scene.push_back(math::Vec3D{0.60 + 0.02 * ix, 0.10 + 0.02 * iy, 0.42 + 0.02 * iz});
      }
    }
  }

  // 3. Workpiece B centered at (0.55, -0.15, 0.43) (2x2x3 = 12 points).
  for (int ix = 0; ix <= 1; ++ix) {
    for (int iy = 0; iy <= 1; ++iy) {
      for (int iz = 0; iz <= 2; ++iz) {
        scene.push_back(math::Vec3D{0.54 + 0.02 * ix, -0.16 + 0.02 * iy, 0.41 + 0.02 * iz});
      }
    }
  }

  // 4. Isolated sensor noise outliers (3 scattered points).
  scene.push_back(math::Vec3D{0.80, 0.25, 0.65});
  scene.push_back(math::Vec3D{0.40, -0.22, 0.72});

  const auto plane = fit_plane_ransac(scene, RansacPlaneConfig{250, 0.012, 42});
  ASSERT_TRUE(plane.has_value());
  EXPECT_NEAR(plane->normal.x, 0.0, 1e-3);
  EXPECT_NEAR(plane->normal.y, 0.0, 1e-3);
  EXPECT_NEAR(plane->normal.z, 1.0, 1e-3);
  EXPECT_NEAR(-plane->d, 0.38, 1e-3);
  EXPECT_EQ(plane->inlier_indices.size(), 625U);

  const auto above_table = remove_indices(scene, plane->inlier_indices);
  const auto clusters = extract_clusters(above_table, ClusterConfig{0.045, 8, 5000});

  ASSERT_EQ(clusters.size(), 2U);  // Noise outliers filtered out!
  // Sorted largest-first: Workpiece A (27 pts) then Workpiece B (12 pts).
  EXPECT_EQ(clusters[0].points.size(), 27U);
  EXPECT_NEAR(clusters[0].centroid.x, 0.60, 1e-3);
  EXPECT_NEAR(clusters[0].centroid.y, 0.10, 1e-3);
  EXPECT_NEAR(clusters[0].centroid.z, 0.44, 1e-3);

  EXPECT_EQ(clusters[1].points.size(), 12U);
  EXPECT_NEAR(clusters[1].centroid.x, 0.55, 1e-3);
  EXPECT_NEAR(clusters[1].centroid.y, -0.15, 1e-3);
  EXPECT_NEAR(clusters[1].centroid.z, 0.43, 1e-3);
}

}  // namespace
}  // namespace apex::perception
