#include "measurepro/plane_fit.hpp"

#include <Eigen/Eigenvalues>
#include <algorithm>
#include <cmath>
#include <numeric>
#include <random>

namespace mp {

Plane3 fit_plane_pca(const std::vector<Vec3>& pts, const std::vector<int>& idx) {
  Plane3 pl;
  if (idx.size() < 3) return pl;
  Vec3 c = Vec3::Zero();
  for (int i : idx) c += pts[i];
  c /= static_cast<double>(idx.size());
  Mat3 cov = Mat3::Zero();
  for (int i : idx) {
    const Vec3 q = pts[i] - c;
    cov.noalias() += q * q.transpose();
  }
  Eigen::SelfAdjointEigenSolver<Mat3> es(cov);
  pl.n = es.eigenvectors().col(0).normalized();
  pl.centroid = c;
  pl.d = pl.n.dot(c);
  pl.rms = std::sqrt(std::max(0.0, es.eigenvalues()(0)) / static_cast<double>(idx.size()));
  pl.inliers = idx;
  return pl;
}

namespace {

bool plane_from_triple(const Vec3& a, const Vec3& b, const Vec3& c, Plane3* out) {
  Vec3 n = (b - a).cross(c - a);
  const double len = n.norm();
  if (len < 1e-6) return false;
  n /= len;
  out->n = n;
  out->d = n.dot(a);
  return true;
}

}  // namespace

std::vector<Plane3> extract_planes(const std::vector<Vec3>& pts, const RansacParams& params) {
  std::vector<int> all(pts.size());
  std::iota(all.begin(), all.end(), 0);
  return extract_planes(pts, all, params);
}

std::vector<Plane3> extract_planes(const std::vector<Vec3>& pts, const std::vector<int>& candidates,
                                   const RansacParams& params) {
  std::vector<Plane3> planes;
  std::mt19937_64 rng(params.seed);
  std::vector<int> remaining = candidates;
  const double r2 = params.local_radius * params.local_radius;
  int consecutive_failures = 0;

  while (static_cast<int>(planes.size()) < params.max_planes &&
         static_cast<int>(remaining.size()) >= params.min_inliers && consecutive_failures < 3) {
    // Random evaluation subset.
    std::vector<int> subset;
    if (static_cast<int>(remaining.size()) <= params.eval_subset) {
      subset = remaining;
    } else {
      subset.reserve(params.eval_subset);
      std::uniform_int_distribution<size_t> pick(0, remaining.size() - 1);
      for (int k = 0; k < params.eval_subset; ++k) subset.push_back(remaining[pick(rng)]);
    }
    const double subset_scale = static_cast<double>(remaining.size()) / subset.size();
    std::uniform_int_distribution<size_t> pick_sub(0, subset.size() - 1);

    Plane3 best;
    int best_count = -1;
    for (int h = 0; h < params.hypotheses; ++h) {
      const Vec3& a = pts[subset[pick_sub(rng)]];
      // Two neighbours of `a` within local_radius.
      int found = 0;
      Vec3 nb[2];
      for (int tries = 0; tries < 128 && found < 2; ++tries) {
        const Vec3& q = pts[subset[pick_sub(rng)]];
        const double dd = (q - a).squaredNorm();
        if (dd < r2 && dd > 1e-4) nb[found++] = q;
      }
      if (found < 2) continue;
      Plane3 hyp;
      if (!plane_from_triple(a, nb[0], nb[1], &hyp)) continue;
      int count = 0;
      for (int i : subset) {
        if (std::abs(hyp.distance(pts[i])) < params.dist_thresh) ++count;
      }
      if (count > best_count) {
        best_count = count;
        best = hyp;
      }
    }
    if (best_count < 0 || best_count * subset_scale < params.min_inliers) {
      ++consecutive_failures;
      continue;
    }

    // Gather full inliers, refine twice with PCA.
    Plane3 pl = best;
    std::vector<int> inl;
    for (int iter = 0; iter < 3; ++iter) {
      inl.clear();
      for (int i : remaining) {
        if (std::abs(pl.distance(pts[i])) < params.dist_thresh) inl.push_back(i);
      }
      if (static_cast<int>(inl.size()) < params.min_inliers) break;
      pl = fit_plane_pca(pts, inl);
    }
    if (static_cast<int>(inl.size()) < params.min_inliers) {
      ++consecutive_failures;
      continue;
    }
    consecutive_failures = 0;
    pl.inliers = inl;

    std::vector<char> taken(pts.size(), 0);
    for (int i : inl) taken[i] = 1;
    std::vector<int> next;
    next.reserve(remaining.size() - inl.size());
    for (int i : remaining) {
      if (!taken[i]) next.push_back(i);
    }
    remaining.swap(next);
    planes.push_back(std::move(pl));
  }
  return planes;
}

}  // namespace mp
