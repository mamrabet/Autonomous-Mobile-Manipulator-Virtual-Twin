/**
 * @file point_cloud_processor.hpp
 * @brief Pure C++20 3D point-cloud processing: workspace cropping, voxel downsampling,
 *        RANSAC dominant-plane segmentation, and Euclidean object clustering.
 */

#ifndef APEX_CORE_PERCEPTION_POINT_CLOUD_PROCESSOR_HPP_
#define APEX_CORE_PERCEPTION_POINT_CLOUD_PROCESSOR_HPP_

#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

#include "core/math/vec3d.hpp"

namespace apex::perception {

/**
 * @brief Axis-aligned 3D bounding box [min, max] in meters.
 */
struct BoundingBox3D {
  math::Vec3D min{0.0, 0.0, 0.0};
  math::Vec3D max{0.0, 0.0, 0.0};

  /// @brief Returns side lengths (dx, dy, dz) in meters.
  [[nodiscard]] math::Vec3D extents() const noexcept { return max - min; }
};

/**
 * @brief Fitted 3D plane model: normal . p + d = 0, with ||normal|| == 1 and normal.z >= 0.
 */
struct PlaneModel {
  math::Vec3D normal{0.0, 0.0, 1.0};
  double d{0.0};
  std::vector<std::size_t> inlier_indices{};
};

/**
 * @brief Configuration for RANSAC plane fitting.
 */
struct RansacPlaneConfig {
  int max_iterations{200};           ///< Number of random 3-point plane hypotheses to evaluate.
  double distance_threshold{0.015};  ///< Inlier perpendicular distance threshold [m].
  std::uint64_t seed{42};            ///< Deterministic PRNG seed for repeatable tests.
};

/**
 * @brief Configuration for BFS 3D Euclidean clustering.
 */
struct ClusterConfig {
  double tolerance{0.04};            ///< Maximum Euclidean distance [m] between adjacent points.
  std::size_t min_cluster_size{10};  ///< Discard noise clusters smaller than this point count.
  std::size_t max_cluster_size{50000};
};

/**
 * @brief Segmented 3D object cluster with centroid and axis-aligned bounding box.
 */
struct ObjectCluster {
  std::vector<math::Vec3D> points{};
  math::Vec3D centroid{0.0, 0.0, 0.0};
  BoundingBox3D bbox{};
};

/// @brief Filters points to those finite points inside the axis-aligned box [box.min, box.max].
[[nodiscard]] std::vector<math::Vec3D> crop_box(const std::vector<math::Vec3D>& points,
                                                const BoundingBox3D& box);

/// @brief Downsamples a point cloud by averaging points falling inside each cubic voxel.
[[nodiscard]] std::vector<math::Vec3D> voxel_downsample(const std::vector<math::Vec3D>& points,
                                                        double leaf_size);

/// @brief Fits the dominant 3D plane (e.g., tabletop) via RANSAC; returns std::nullopt if < 3 pts.
[[nodiscard]] std::optional<PlaneModel> fit_plane_ransac(const std::vector<math::Vec3D>& points,
                                                         const RansacPlaneConfig& config = {});

/// @brief Returns a new cloud excluding all indices listed in `indices_to_remove`.
[[nodiscard]] std::vector<math::Vec3D> remove_indices(
    const std::vector<math::Vec3D>& points, const std::vector<std::size_t>& indices_to_remove);

/// @brief Groups points into 3D connected components within `config.tolerance`, sorted
/// largest-first.
[[nodiscard]] std::vector<ObjectCluster> extract_clusters(const std::vector<math::Vec3D>& points,
                                                          const ClusterConfig& config = {});

}  // namespace apex::perception

#endif  // APEX_CORE_PERCEPTION_POINT_CLOUD_PROCESSOR_HPP_
