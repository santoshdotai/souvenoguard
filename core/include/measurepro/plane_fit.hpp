// Sequential RANSAC plane extraction on a fused, gravity-aligned point cloud
// (§3.7). Hypotheses are drawn from spatially local triples, which keeps the
// hit rate high for planes holding only a small fraction of the cloud.
#pragma once

#include <cstdint>
#include <vector>

#include "measurepro/types.hpp"

namespace mp {

struct Plane3 {
  Vec3 n = Vec3::UnitZ();  // unit normal
  double d = 0.0;          // plane: n . p = d
  Vec3 centroid = Vec3::Zero();
  double rms = 0.0;        // RMS point-to-plane residual of inliers
  std::vector<int> inliers;

  double distance(const Vec3& p) const { return n.dot(p) - d; }
};

struct RansacParams {
  double dist_thresh = 0.02;    // inlier band (m); set to ~2.5x point sigma
  int hypotheses = 400;         // per extracted plane
  int eval_subset = 4000;       // hypotheses are scored on a random subset
  double local_radius = 1.0;    // triple sampling radius (m)
  int min_inliers = 200;        // stop when the best plane is smaller
  int max_planes = 40;
  uint64_t seed = 1;
};

// Least-squares (PCA) plane through the given point indices.
Plane3 fit_plane_pca(const std::vector<Vec3>& pts, const std::vector<int>& idx);

// Extract planes largest-first. Each point is assigned to at most one plane.
std::vector<Plane3> extract_planes(const std::vector<Vec3>& pts, const std::vector<int>& candidates,
                                   const RansacParams& params);
std::vector<Plane3> extract_planes(const std::vector<Vec3>& pts, const RansacParams& params);

}  // namespace mp
