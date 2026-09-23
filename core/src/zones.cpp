#include "measurepro/zones.hpp"

#include <algorithm>
#include <cmath>
#include <map>

namespace mp {

namespace {

bool cell_touches_polygon(const Vec2& lo, const Vec2& hi, const std::vector<Vec2>& poly) {
  const int k = 6;
  for (int i = 0; i <= k; ++i) {
    for (int j = 0; j <= k; ++j) {
      const Vec2 p(lo.x() + (hi.x() - lo.x()) * (i + 0.5) / (k + 1),
                   lo.y() + (hi.y() - lo.y()) * (j + 0.5) / (k + 1));
      if (point_in_polygon(p, poly)) return true;
    }
  }
  return false;
}

double dist_to_boundary(const Vec2& p, const std::vector<Vec2>& poly) {
  double best = 1e300;
  for (size_t i = 0; i < poly.size(); ++i) {
    const Vec2& a = poly[i];
    const Vec2& b = poly[(i + 1) % poly.size()];
    const Vec2 ab = b - a;
    const double t = std::clamp((p - a).dot(ab) / std::max(ab.squaredNorm(), 1e-12), 0.0, 1.0);
    best = std::min(best, (a + t * ab - p).norm());
  }
  return best;
}

}  // namespace

ZonePlan plan_zones(const std::vector<Vec2>& outline, const ZonePlanParams& params) {
  ZonePlan plan;
  if (outline.size() < 3) return plan;
  Vec2 lo = outline[0], hi = outline[0];
  for (const auto& p : outline) {
    lo = lo.cwiseMin(p);
    hi = hi.cwiseMax(p);
  }
  plan.floor_area_m2 = polygon_area(outline);
  const Vec2 size = hi - lo;

  if (plan.floor_area_m2 <= params.single_zone_max_m2) {
    plan.single_zone = true;
    Zone z;
    z.core_min = z.scan_min = lo;
    z.core_max = z.scan_max = hi;
    plan.zones.push_back(z);
    // Two markers at opposite inset corners lock scale and drift.
    const Vec2 in(params.anchor_inset, params.anchor_inset);
    std::vector<Vec2> cand = {lo + in, hi - in, Vec2(lo.x(), hi.y()) + Vec2(in.x(), -in.y()),
                              Vec2(hi.x(), lo.y()) + Vec2(-in.x(), in.y())};
    for (const auto& c : cand) {
      if (plan.anchors.size() >= 2) break;
      if (point_in_polygon(c, outline)) {
        AnchorSite a;
        a.id = static_cast<int>(plan.anchors.size());
        a.pos = c;
        a.on_boundary = true;
        plan.anchors.push_back(a);
      }
    }
    for (const auto& a : plan.anchors) plan.zones[0].anchors.push_back(a.id);
    return plan;
  }

  plan.single_zone = false;
  const double side = std::sqrt(params.target_zone_m2);
  int nx = std::max(1, static_cast<int>(std::ceil(size.x() / side)));
  int ny = std::max(1, static_cast<int>(std::ceil(size.y() / side)));
  while ((size.x() / nx) * (size.y() / ny) > params.max_zone_m2) {
    if (size.x() / nx > size.y() / ny) ++nx; else ++ny;
  }
  plan.nx = nx;
  plan.ny = ny;
  const Vec2 cell(size.x() / nx, size.y() / ny);
  const Vec2 ov = params.overlap_frac * cell;

  std::vector<std::vector<int>> cell_id(nx, std::vector<int>(ny, -1));
  for (int gx = 0; gx < nx; ++gx) {
    for (int gy = 0; gy < ny; ++gy) {
      Zone z;
      z.gx = gx;
      z.gy = gy;
      z.core_min = lo + Vec2(gx * cell.x(), gy * cell.y());
      z.core_max = z.core_min + cell;
      if (!cell_touches_polygon(z.core_min, z.core_max, outline)) continue;
      z.scan_min = (z.core_min - ov).cwiseMax(lo);
      z.scan_max = (z.core_max + ov).cwiseMin(hi);
      z.id = static_cast<int>(plan.zones.size());
      cell_id[gx][gy] = z.id;
      plan.zones.push_back(z);
    }
  }

  // Anchors at grid junctions touching at least one kept zone.
  for (int jx = 0; jx <= nx; ++jx) {
    for (int jy = 0; jy <= ny; ++jy) {
      Vec2 centre_sum = Vec2::Zero();
      int count = 0;
      for (int dx = -1; dx <= 0; ++dx) {
        for (int dy = -1; dy <= 0; ++dy) {
          const int gx = jx + dx, gy = jy + dy;
          if (gx < 0 || gy < 0 || gx >= nx || gy >= ny || cell_id[gx][gy] < 0) continue;
          const Zone& z = plan.zones[cell_id[gx][gy]];
          centre_sum += 0.5 * (z.core_min + z.core_max);
          ++count;
        }
      }
      if (count == 0) continue;
      Vec2 p = lo + Vec2(jx * cell.x(), jy * cell.y());
      AnchorSite a;
      if (!point_in_polygon(p, outline) || dist_to_boundary(p, outline) < params.anchor_inset) {
        // Pull the marker inward, towards the adjacent zone centres.
        const Vec2 dir = (centre_sum / count - p).normalized();
        const Vec2 moved = p + dir * params.anchor_inset * (count == 1 ? std::sqrt(2.0) : 1.0);
        if (!point_in_polygon(moved, outline)) continue;
        p = moved;
        a.on_boundary = true;
      }
      a.id = static_cast<int>(plan.anchors.size());
      a.pos = p;
      plan.anchors.push_back(a);
    }
  }
  for (auto& z : plan.zones) {
    for (const auto& a : plan.anchors) {
      if ((a.pos.array() >= z.scan_min.array() - 1e-9).all() &&
          (a.pos.array() <= z.scan_max.array() + 1e-9).all()) {
        z.anchors.push_back(a.id);
      }
    }
  }
  return plan;
}

}  // namespace mp
