#include "core/perception/point_cloud_processor.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <queue>
#include <random>
#include <unordered_map>

namespace apex::perception {

namespace {

struct VoxelKey {
  std::int64_t ix{0};
  std::int64_t iy{0};
  std::int64_t iz{0};

  bool operator==(const VoxelKey& other) const noexcept = default;
};

struct VoxelKeyHash {
  std::size_t operator()(const VoxelKey& k) const noexcept {
    // Large prime mixing for low-collision 3D integer grid hashing.
    const std::size_t h1 = std::hash<std::int64_t>{}(k.ix);
    const std::size_t h2 = std::hash<std::int64_t>{}(k.iy);
    const std::size_t h3 = std::hash<std::int64_t>{}(k.iz);
    return h1 ^ (h2 * 0x9e3779b97f4a7c15ULL + 0x9e3779b9 + (h1 << 6) + (h1 >> 2)) ^
           (h3 * 0xbf58476d1ce4e5b9ULL);
  }
};

}  // namespace

std::vector<math::Vec3D> crop_box(const std::vector<math::Vec3D>& points,
                                  const BoundingBox3D& box) {
  std::vector<math::Vec3D> out;
  out.reserve(points.size());
  // Discard non-finite points and anything outside the axis-aligned ROI box.
  for (const math::Vec3D& p : points) {
    if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) {
      continue;
    }
    if (p.x >= box.min.x && p.x <= box.max.x && p.y >= box.min.y && p.y <= box.max.y &&
        p.z >= box.min.z && p.z <= box.max.z) {
      out.push_back(p);
    }
  }
  return out;
}

std::vector<math::Vec3D> voxel_downsample(const std::vector<math::Vec3D>& points,
                                          double leaf_size) {
  if (leaf_size <= 1e-6 || points.empty()) {
    return points;
  }

  struct Accumulator {
    math::Vec3D sum{0.0, 0.0, 0.0};
    std::size_t count{0};
  };

  std::unordered_map<VoxelKey, Accumulator, VoxelKeyHash> grid;
  grid.reserve(points.size() / 2 + 1);

  // Bucket points into cubic voxels using std::floor so negative coordinates map consistently.
  for (const math::Vec3D& p : points) {
    if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) {
      continue;
    }
    const VoxelKey key{
        static_cast<std::int64_t>(std::floor(p.x / leaf_size)),
        static_cast<std::int64_t>(std::floor(p.y / leaf_size)),
        static_cast<std::int64_t>(std::floor(p.z / leaf_size)),
    };
    Accumulator& acc = grid[key];
    acc.sum = acc.sum + p;
    ++acc.count;
  }

  // Replace each occupied voxel with the centroid of its contained points.
  std::vector<math::Vec3D> downsampled;
  downsampled.reserve(grid.size());
  for (const auto& [key, acc] : grid) {
    (void)key;
    downsampled.push_back(acc.sum * (1.0 / static_cast<double>(acc.count)));
  }
  return downsampled;
}

std::optional<PlaneModel> fit_plane_ransac(const std::vector<math::Vec3D>& points,
                                           const RansacPlaneConfig& config) {
  if (points.size() < 3) {
    return std::nullopt;
  }

  const int max_iters = std::max(1, config.max_iterations);
  const double thresh = std::max(1e-6, config.distance_threshold);

  std::mt19937_64 rng(config.seed);
  std::uniform_int_distribution<std::size_t> dist(0, points.size() - 1);

  bool found = false;
  math::Vec3D best_normal{0.0, 0.0, 1.0};
  double best_d = 0.0;
  std::size_t best_inlier_count = 0;

  for (int iter = 0; iter < max_iters; ++iter) {
    const std::size_t i1 = dist(rng);
    const std::size_t i2 = dist(rng);
    const std::size_t i3 = dist(rng);
    if (i1 == i2 || i1 == i3 || i2 == i3) {
      continue;
    }

    const math::Vec3D& p1 = points[i1];
    const math::Vec3D& p2 = points[i2];
    const math::Vec3D& p3 = points[i3];

    // Fit plane through 3 random points: n = (p2 - p1) x (p3 - p1) normalized.
    const math::Vec3D cross = (p2 - p1).cross(p3 - p1);
    const double area2 = cross.norm();
    if (area2 <= 1e-9) {
      continue;  // Collinear triplet; skip degenerate plane hypothesis.
    }

    // Orient normal upward (+Z hemisphere) so signed height n.p + d > 0 always means "above table".
    math::Vec3D normal = cross * (1.0 / area2);
    if (normal.z < 0.0) {
      normal = -normal;
    }
    const double d = -normal.dot(p1);

    // Score hypothesis by counting inliers within perpendicular distance `thresh`.
    std::size_t inlier_count = 0;
    for (const math::Vec3D& p : points) {
      if (std::abs(normal.dot(p) + d) <= thresh) {
        ++inlier_count;
      }
    }

    if (!found || inlier_count > best_inlier_count) {
      found = true;
      best_normal = normal;
      best_d = d;
      best_inlier_count = inlier_count;
    }
  }

  if (!found) {
    return std::nullopt;
  }

  // Collect final inlier index list for the winning dominant plane model.
  PlaneModel model;
  model.normal = best_normal;
  model.d = best_d;
  model.inlier_indices.reserve(best_inlier_count);
  for (std::size_t i = 0; i < points.size(); ++i) {
    if (std::abs(best_normal.dot(points[i]) + best_d) <= thresh) {
      model.inlier_indices.push_back(i);
    }
  }
  return model;
}

std::vector<math::Vec3D> remove_indices(const std::vector<math::Vec3D>& points,
                                        const std::vector<std::size_t>& indices_to_remove) {
  std::vector<std::uint8_t> removed(points.size(), 0);
  for (std::size_t idx : indices_to_remove) {
    if (idx < points.size()) {
      removed[idx] = 1;
    }
  }

  std::vector<math::Vec3D> remaining;
  remaining.reserve(points.size());
  for (std::size_t i = 0; i < points.size(); ++i) {
    if (removed[i] == 0) {
      remaining.push_back(points[i]);
    }
  }
  return remaining;
}

std::vector<ObjectCluster> extract_clusters(const std::vector<math::Vec3D>& points,
                                            const ClusterConfig& config) {
  if (points.empty()) {
    return {};
  }

  const double tol = std::max(1e-6, config.tolerance);
  const double tol_sq = tol * tol;

  // Spatial hash acceleration: each point only queries its own voxel + 26 adjacent voxels (O(N)).
  std::unordered_map<VoxelKey, std::vector<std::size_t>, VoxelKeyHash> spatial_grid;
  spatial_grid.reserve(points.size());

  auto to_voxel = [tol](const math::Vec3D& p) -> VoxelKey {
    return VoxelKey{
        static_cast<std::int64_t>(std::floor(p.x / tol)),
        static_cast<std::int64_t>(std::floor(p.y / tol)),
        static_cast<std::int64_t>(std::floor(p.z / tol)),
    };
  };

  for (std::size_t i = 0; i < points.size(); ++i) {
    spatial_grid[to_voxel(points[i])].push_back(i);
  }

  std::vector<std::uint8_t> visited(points.size(), 0);
  std::vector<ObjectCluster> clusters;

  for (std::size_t i = 0; i < points.size(); ++i) {
    if (visited[i] != 0) {
      continue;
    }

    // Flood-fill (BFS) connected component within Euclidean radius `tol`.
    std::queue<std::size_t> q;
    q.push(i);
    visited[i] = 1;

    std::vector<math::Vec3D> cluster_pts;
    while (!q.empty()) {
      const std::size_t curr = q.front();
      q.pop();
      const math::Vec3D& p = points[curr];
      cluster_pts.push_back(p);

      const VoxelKey base = to_voxel(p);
      for (std::int64_t dz = -1; dz <= 1; ++dz) {
        for (std::int64_t dy = -1; dy <= 1; ++dy) {
          for (std::int64_t dx = -1; dx <= 1; ++dx) {
            const auto it = spatial_grid.find(VoxelKey{base.ix + dx, base.iy + dy, base.iz + dz});
            if (it == spatial_grid.end()) {
              continue;
            }
            for (std::size_t nb : it->second) {
              if (visited[nb] != 0) {
                continue;
              }
              const math::Vec3D diff = points[nb] - p;
              if (diff.dot(diff) <= tol_sq) {
                visited[nb] = 1;
                q.push(nb);
              }
            }
          }
        }
      }
    }

    if (cluster_pts.size() < config.min_cluster_size ||
        cluster_pts.size() > config.max_cluster_size) {
      continue;
    }

    // Compute cluster centroid and tight axis-aligned bounding box.
    math::Vec3D sum{0.0, 0.0, 0.0};
    math::Vec3D bmin = cluster_pts.front();
    math::Vec3D bmax = cluster_pts.front();
    for (const math::Vec3D& pt : cluster_pts) {
      sum = sum + pt;
      bmin.x = std::min(bmin.x, pt.x);
      bmin.y = std::min(bmin.y, pt.y);
      bmin.z = std::min(bmin.z, pt.z);
      bmax.x = std::max(bmax.x, pt.x);
      bmax.y = std::max(bmax.y, pt.y);
      bmax.z = std::max(bmax.z, pt.z);
    }

    ObjectCluster cluster;
    cluster.centroid = sum * (1.0 / static_cast<double>(cluster_pts.size()));
    cluster.bbox = BoundingBox3D{bmin, bmax};
    cluster.points = std::move(cluster_pts);
    clusters.push_back(std::move(cluster));
  }

  // Return largest object clusters first so primary tabletop workpieces appear at index 0.
  std::sort(clusters.begin(), clusters.end(), [](const ObjectCluster& a, const ObjectCluster& b) {
    return a.points.size() > b.points.size();
  });
  return clusters;
}

}  // namespace apex::perception
