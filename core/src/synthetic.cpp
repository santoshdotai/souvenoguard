#include "measurepro/synthetic.hpp"

#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <random>

namespace mp {

namespace {

struct Rng {
  std::mt19937_64 g;
  std::normal_distribution<double> n{0.0, 1.0};
  std::uniform_real_distribution<double> u{0.0, 1.0};
  explicit Rng(uint64_t seed) : g(seed) {}
  double N(double s = 1.0) { return s * n(g); }
  double U(double a = 0.0, double b = 1.0) { return a + (b - a) * u(g); }
};

bool in_box(const Vec2& p, const SynthFurniture& f) {
  return p.x() >= f.min.x() && p.x() <= f.max.x() && p.y() >= f.min.y() && p.y() <= f.max.y();
}

std::vector<Vec2> rect(double x0, double y0, double x1, double y1) {
  return {Vec2(x0, y0), Vec2(x1, y0), Vec2(x1, y1), Vec2(x0, y1)};
}

}  // namespace

std::vector<Vec2> rectangle_outline(double area_m2, double aspect) {
  const double w = std::sqrt(area_m2 * aspect);
  const double h = area_m2 / w;
  return rect(0, 0, w, h);
}

SynthRoomSample synthesize_room(const SynthRoomSpec& spec, const SensorSim& sensor, uint64_t seed) {
  Rng r(seed);
  const TierAssumptions& a = sensor.a;
  SynthRoomSample out;
  const auto& poly = spec.polygon;
  const int n = static_cast<int>(poly.size());
  const double H = spec.ceiling;

  const double yaw = r.U(-kPi, kPi);
  const Vec2 T(r.U(-5, 5), r.U(-5, 5));
  const double z0 = -1.4 + r.U(-0.1, 0.1);
  const double scale_err = r.N(a.scale_sigma);
  out.true_scale_error = scale_err;
  const double sigma = a.point_sigma * spec.noise_mult;
  const Eigen::Rotation2Dd R(yaw);

  double perim = 0;
  for (int k = 0; k < n; ++k) perim += (poly[(k + 1) % n] - poly[k]).norm();
  const double area = polygon_area(poly);
  double density = a.density * spec.density_mult;
  const double surface = perim * H + 1.45 * area;
  density = std::min(density, 90000.0 / surface);

  auto emit = [&](const Vec3& p, Label lab) {
    const Vec2 w = R * p.head<2>() + T;
    Vec3 q(w.x(), w.y(), p.z() + z0);
    q += Vec3(r.N(sigma), r.N(sigma), r.N(sigma));
    q *= 1.0 + scale_err;
    out.cloud.points.push_back(q);
    if (sensor.labels) {
      if (r.U() < a.label_error) {
        static const Label choices[] = {Label::Wall, Label::Floor, Label::Ceiling, Label::Clutter};
        lab = choices[static_cast<int>(r.U(0, 3.999))];
      }
      out.cloud.labels.push_back(lab);
    }
  };
  auto occluded = [&](const Vec2& p, const Vec2& inward, double h) {
    for (const auto& f : spec.furniture) {
      if (h >= f.height) continue;
      for (double depth : {0.05, 0.3, 0.6}) {
        if (in_box(p + inward * depth, f)) return true;
      }
    }
    return false;
  };
  auto in_column = [&](const Vec2& p) {
    for (const auto& c : spec.columns)
      if (point_in_polygon(p, c)) return true;
    return false;
  };

  // Walls.
  for (int k = 0; k < n; ++k) {
    const Vec2 A = poly[k], B = poly[(k + 1) % n];
    const double L = (B - A).norm();
    const Vec2 dir = (B - A) / L;
    const Vec2 inward(-dir.y(), dir.x());
    const double bias = r.N(a.wall_bias_sigma);
    const int cnt = static_cast<int>(density * L * H);
    for (int i = 0; i < cnt; ++i) {
      const double u = r.U(0, L), h = r.U(0, H);
      bool hole = false;
      for (const auto& o : spec.openings) {
        if (o.wall == k && u >= o.u0 && u <= o.u1 && h >= o.bottom && h <= o.top) hole = true;
      }
      if (hole) continue;
      if (k == spec.glass_wall && r.U() > spec.glass_keep) continue;
      const Vec2 p = A + dir * u;
      if (occluded(p, inward, h)) continue;
      const Vec2 pb = p + inward * bias;
      emit(Vec3(pb.x(), pb.y(), h), Label::Wall);
    }
  }
  // Columns (floor to ceiling, labelled wall).
  for (const auto& c : spec.columns) {
    for (size_t k = 0; k < c.size(); ++k) {
      const Vec2 A = c[k], B = c[(k + 1) % c.size()];
      const double L = (B - A).norm();
      const int cnt = static_cast<int>(density * L * H);
      for (int i = 0; i < cnt; ++i) {
        const Vec2 p = A + (B - A) * r.U();
        emit(Vec3(p.x(), p.y(), r.U(0, H)), Label::Wall);
      }
    }
  }
  // Floor and ceiling.
  Vec2 lo = poly[0], hi = poly[0];
  for (const auto& p : poly) {
    lo = lo.cwiseMin(p);
    hi = hi.cwiseMax(p);
  }
  const double fbias = r.N(a.height_bias_sigma), cbias = r.N(a.height_bias_sigma);
  auto fill = [&](double frac, double z, Label lab, bool skip_furniture) {
    const int cnt = static_cast<int>(density * area * frac);
    int made = 0, guard = 0;
    while (made < cnt && guard++ < cnt * 20) {
      const Vec2 p(r.U(lo.x(), hi.x()), r.U(lo.y(), hi.y()));
      if (!point_in_polygon(p, poly) || in_column(p)) continue;
      ++made;
      if (skip_furniture) {
        bool hit = false;
        for (const auto& f : spec.furniture) hit |= in_box(p, f);
        if (hit) continue;
      }
      emit(Vec3(p.x(), p.y(), z), lab);
    }
  };
  fill(0.85, fbias, Label::Floor, true);
  fill(0.6, H + cbias, Label::Ceiling, false);
  // Furniture: top + sides.
  for (const auto& f : spec.furniture) {
    const Vec2 sz = f.max - f.min;
    const int top = static_cast<int>(density * sz.prod());
    for (int i = 0; i < top; ++i) {
      emit(Vec3(r.U(f.min.x(), f.max.x()), r.U(f.min.y(), f.max.y()), f.height), Label::Clutter);
    }
    const auto fp = rect(f.min.x(), f.min.y(), f.max.x(), f.max.y());
    for (int k = 0; k < 4; ++k) {
      const Vec2 A = fp[k], B = fp[(k + 1) % 4];
      const int cnt = static_cast<int>(density * (B - A).norm() * f.height);
      for (int i = 0; i < cnt; ++i) {
        const Vec2 p = A + (B - A) * r.U();
        emit(Vec3(p.x(), p.y(), r.U(0, f.height)), Label::Clutter);
      }
    }
  }
  // Outliers (people, reflections, depth flying pixels).
  const int nout = static_cast<int>(a.outlier_frac * out.cloud.points.size());
  for (int i = 0; i < nout; ++i) {
    emit(Vec3(r.U(lo.x(), hi.x()), r.U(lo.y(), hi.y()), r.U(0, H)), Label::Clutter);
  }

  for (const auto& p : poly) out.gt_polygon.push_back(R * p + T);
  out.gt_ceiling = H;
  return out;
}

std::vector<SynthRoomSpec> standard_room_suite() {
  std::vector<SynthRoomSpec> s;
  auto add = [&](std::string name, std::vector<Vec2> poly, double ceil = 2.7) {
    SynthRoomSpec r;
    r.name = std::move(name);
    r.polygon = std::move(poly);
    r.ceiling = ceil;
    s.push_back(r);
    return &s.back();
  };
  const SynthOpening door0{0, 0.5, 1.4, 0.0, 2.05};

  add("small_3x3", rect(0, 0, 3, 3))->openings = {door0};
  {
    auto* r = add("bedroom_4x3.5", rect(0, 0, 4, 3.5));
    r->openings = {door0, {2, 1.0, 2.5, 0.9, 2.1}};
    r->furniture = {{Vec2(1.0, 1.5), Vec2(2.6, 3.5), 0.6}};
  }
  {
    auto* r = add("living_6x4.5", rect(0, 0, 6, 4.5), 2.9);
    r->openings = {door0, {1, 1.0, 3.0, 0.8, 2.2}};
    r->furniture = {{Vec2(0.5, 3.6), Vec2(3.0, 4.5), 0.9}, {Vec2(2.0, 1.5), Vec2(3.2, 2.3), 0.45}};
  }
  add("hall_12x8", rect(0, 0, 12, 8), 3.2)->openings = {door0, {2, 3, 4.8, 0, 2.1}};
  add("large_20x12", rect(0, 0, 20, 12), 3.5)->openings = {{0, 2, 4, 0, 2.4}};
  add("corridor_1.8x12", rect(0, 0, 12, 1.8))->openings = {{2, 5, 5.9, 0, 2.05}};
  add("L_6x6", {Vec2(0, 0), Vec2(6, 0), Vec2(6, 3), Vec2(3, 3), Vec2(3, 6), Vec2(0, 6)});
  add("L_10x8", {Vec2(0, 0), Vec2(10, 0), Vec2(10, 4), Vec2(6, 4), Vec2(6, 8), Vec2(0, 8)}, 3.0);
  add("U_8x6", {Vec2(0, 0), Vec2(8, 0), Vec2(8, 6), Vec2(5.5, 6), Vec2(5.5, 3), Vec2(2.5, 3),
                Vec2(2.5, 6), Vec2(0, 6)});
  add("T_9x7", {Vec2(3, 0), Vec2(6, 0), Vec2(6, 4), Vec2(9, 4), Vec2(9, 7), Vec2(0, 7), Vec2(0, 4),
                Vec2(3, 4)});
  add("trapezoid_7x5", {Vec2(0, 0), Vec2(7, 0), Vec2(6, 5), Vec2(1, 5)});
  add("near_manhattan_1.5deg", {Vec2(0, 0), Vec2(8, 0), Vec2(8 + 6 * std::tan(deg2rad(1.5)), 6),
                                Vec2(0, 6)});
  add("chamfer_6x5", {Vec2(0, 0), Vec2(6, 0), Vec2(6, 3.5), Vec2(4.5, 5), Vec2(0, 5)});
  {
    std::vector<Vec2> hex;
    for (int k = 0; k < 6; ++k) hex.push_back(3.5 * Vec2(std::cos(k * kPi / 3), std::sin(k * kPi / 3)));
    add("hexagon_r3.5", hex);
  }
  {
    auto* r = add("office_cluttered_7x5", rect(0, 0, 7, 5));
    r->openings = {door0};
    r->furniture = {{Vec2(0.0, 0.0 + 1.6), Vec2(0.7, 4.0), 1.1},  // cabinets along wall 3
                    {Vec2(1.5, 4.2), Vec2(5.5, 5.0), 0.75},       // desks along wall 2
                    {Vec2(6.3, 0.5), Vec2(7.0, 3.0), 1.2},        // shelving along wall 1
                    {Vec2(2.5, 1.5), Vec2(4.0, 2.5), 0.75}};      // meeting table
  }
  add("glass_wall_5x4", rect(0, 0, 5, 4))->glass_wall = 1;
  add("column_10x8", rect(0, 0, 10, 8), 3.0)->columns = {rect(4.7, 3.7, 5.3, 4.3)};
  add("jog_6.3x5", {Vec2(0, 0), Vec2(6, 0), Vec2(6, 2), Vec2(6.3, 2), Vec2(6.3, 5), Vec2(0, 5)});
  {
    auto* r = add("low_light_5x4", rect(0, 0, 5, 4));
    r->noise_mult = 1.6;
    r->density_mult = 0.6;
    r->openings = {door0};
  }
  {
    auto* r = add("kitchen_4x3", rect(0, 0, 4, 3));
    r->furniture = {{Vec2(0, 0), Vec2(4, 0.6), 0.9}, {Vec2(3.4, 0.6), Vec2(4, 3), 0.9}};
    r->openings = {{2, 0.3, 1.2, 0, 2.05}};
  }
  {
    auto* r = add("studio_8x6", rect(0, 0, 8, 6), 2.8);
    r->openings = {door0, {1, 4.0, 4.9, 0, 2.05}, {2, 1, 2.5, 0.9, 2.1}, {2, 4, 5.5, 0.9, 2.1},
                   {3, 2, 3.2, 1.0, 2.0}};
    r->furniture = {{Vec2(5.5, 4.0), Vec2(7.5, 6.0), 0.55}};
  }
  add("square_5x5", rect(0, 0, 5, 5));
  return s;
}

FloorSimResult simulate_floor(const FloorSimParams& P) {
  FloorSimResult res;
  Rng r(P.seed);
  res.plan = plan_zones(P.outline, P.zones);
  const double mm = P.model_mismatch;

  // Outline corners: outline vertices plus crossings with the zone grid, so
  // every wall between two corners is at most one zone long.
  Vec2 glo = res.plan.zones[0].core_min, ghi = res.plan.zones[0].core_max;
  for (const auto& z : res.plan.zones) {
    glo = glo.cwiseMin(z.core_min);
    ghi = ghi.cwiseMax(z.core_max);
  }
  const Vec2 cell = res.plan.zones[0].core_max - res.plan.zones[0].core_min;
  std::vector<Vec2> corners;
  const int no = static_cast<int>(P.outline.size());
  for (int k = 0; k < no; ++k) {
    const Vec2 A = P.outline[k], B = P.outline[(k + 1) % no];
    corners.push_back(A);
    std::vector<double> ts;
    for (int i = 1; i < res.plan.nx; ++i) {
      const double x = glo.x() + i * cell.x();
      if (std::abs(B.x() - A.x()) > 1e-9) {
        const double t = (x - A.x()) / (B.x() - A.x());
        if (t > 1e-6 && t < 1 - 1e-6) ts.push_back(t);
      }
    }
    for (int j = 1; j < res.plan.ny; ++j) {
      const double y = glo.y() + j * cell.y();
      if (std::abs(B.y() - A.y()) > 1e-9) {
        const double t = (y - A.y()) / (B.y() - A.y());
        if (t > 1e-6 && t < 1 - 1e-6) ts.push_back(t);
      }
    }
    std::sort(ts.begin(), ts.end());
    for (double t : ts) corners.push_back(A + t * (B - A));
  }

  std::map<int, Pose2> gt_m;
  for (const auto& a : res.plan.anchors) gt_m[a.id] = {a.pos.x(), a.pos.y(), r.U(-kPi, kPi)};

  for (const auto& z : res.plan.zones) {
    ZoneBundle b;
    b.zone_id = z.id;
    b.device_id = "sim";
    b.session_id = "zone" + std::to_string(z.id);
    const Vec2 c0 = z.core_min + Vec2(P.path_inset, P.path_inset);
    const Vec2 c2 = z.core_max - Vec2(P.path_inset, P.path_inset);
    const std::vector<Vec2> loop = {c0, Vec2(c2.x(), c0.y()), c2, Vec2(c0.x(), c2.y())};
    std::vector<Pose2> gt;
    for (int e = 0; e < 4; ++e) {
      const Vec2 A = loop[e], B = loop[(e + 1) % 4];
      const double L = (B - A).norm();
      const double heading = std::atan2(B.y() - A.y(), B.x() - A.x());
      const int steps = std::max(1, static_cast<int>(std::round(L / P.step)));
      for (int s = 0; s < steps; ++s) {
        const Vec2 p = A + (B - A) * (static_cast<double>(s) / steps);
        gt.push_back({p.x(), p.y(), heading});
      }
    }
    b.num_keyframes = static_cast<int>(gt.size());
    const double scale_bias = r.N(P.odo_scale_bias_sigma * mm);
    const double yaw_bias = deg2rad(r.N(P.odo_yaw_bias_deg_per_m * mm));
    for (size_t k = 0; k + 1 < gt.size(); ++k) {
      const Pose2 d = gt[k].between(gt[k + 1]);
      const double len = d.t().norm();
      KeyframeLink l;
      l.delta = {d.x * (1 + scale_bias) + r.N(P.odo_white_t * mm),
                 d.y * (1 + scale_bias) + r.N(P.odo_white_t * mm),
                 wrap_angle(d.theta + yaw_bias * len + deg2rad(r.N(P.odo_white_theta_deg * mm)))};
      const double st = P.odo_model_t;
      const double sth = deg2rad(P.odo_model_theta_deg);
      l.info = Vec3(1 / (st * st), 1 / (st * st), 1 / (sth * sth)).asDiagonal();
      b.odometry.push_back(l);
    }
    // One observation per anchor / corner per session, from the closest keyframe.
    auto closest = [&](const Vec2& p, double* dist) {
      int best = 0;
      double bd = 1e300;
      for (size_t k = 0; k < gt.size(); ++k) {
        const double dd = (gt[k].t() - p).norm();
        if (dd < bd) {
          bd = dd;
          best = static_cast<int>(k);
        }
      }
      *dist = bd;
      return best;
    };
    for (const auto& [id, M] : gt_m) {
      double dist;
      const int k = closest(M.t(), &dist);
      if (dist > P.observe_range) continue;
      const Pose2 rel = gt[k].between(M);
      const double sp = P.marker_sigma_base + P.marker_sigma_per_m * dist;
      const double sth = deg2rad(P.marker_sigma_theta_deg);
      MarkerObservation m;
      m.keyframe = k;
      m.marker_id = id;
      m.rel = {rel.x + r.N(sp * mm), rel.y + r.N(sp * mm), wrap_angle(rel.theta + r.N(sth * mm))};
      m.info = Vec3(1 / (sp * sp), 1 / (sp * sp), 1 / (sth * sth)).asDiagonal();
      b.markers.push_back(m);
    }
    for (size_t ci = 0; ci < corners.size(); ++ci) {
      double dist;
      const int k = closest(corners[ci], &dist);
      if (dist > P.observe_range + 0.5) continue;
      const Vec2 rel = gt[k].inverse_transform(corners[ci]);
      const double sc = P.corner_sigma_base + P.corner_sigma_per_m * dist;
      CornerObservation c;
      c.keyframe = k;
      c.corner_id = static_cast<int>(ci);
      c.rel = rel + Vec2(r.N(sc * mm), r.N(sc * mm));
      c.info = Mat2::Identity() / (sc * sc);
      b.corners.push_back(c);
    }
    if (gt.size() > 2) {
      LoopClosureObs l;
      l.kf_from = b.num_keyframes - 1;
      l.kf_to = 0;
      const Pose2 rel = gt.back().between(gt.front());
      const double st = P.loop_sigma_t, sth = deg2rad(P.loop_sigma_theta_deg);
      l.rel = {rel.x + r.N(st * mm), rel.y + r.N(st * mm), wrap_angle(rel.theta + r.N(sth * mm))};
      l.info = Vec3(1 / (st * st), 1 / (st * st), 1 / (sth * sth)).asDiagonal();
      b.loops.push_back(l);
    }
    res.bundles.push_back(std::move(b));
  }

  if (P.laser_between_far_anchors && gt_m.size() >= 2) {
    const Vec2 o = gt_m.at(0).t();
    int far = -1;
    double fd = 0;
    for (const auto& [id, M] : gt_m) {
      const double d = (M.t() - o).norm();
      if (d <= P.laser_max_range && d > fd) {
        fd = d;
        far = id;
      }
    }
    if (far > 0) res.ranges.push_back({0, far, fd + r.N(P.laser_sigma), P.laser_sigma, "laser"});
  }

  // Express ground truth in the origin marker's frame (the solver's gauge).
  const Pose2 inv0 = gt_m.at(0).inverse();
  for (const auto& [id, M] : gt_m) res.gt_markers[id] = inv0.compose(M);
  for (size_t ci = 0; ci < corners.size(); ++ci) {
    res.gt_corners[static_cast<int>(ci)] = inv0.transform(corners[ci]);
    res.outline_ids.push_back(static_cast<int>(ci));
  }
  return res;
}

}  // namespace mp
