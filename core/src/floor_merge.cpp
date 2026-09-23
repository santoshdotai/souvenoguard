#include "measurepro/floor_merge.hpp"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <istream>
#include <ostream>
#include <set>
#include <sstream>

namespace mp {

namespace {

void write_mat(std::ostream& os, const Eigen::MatrixXd& m) {
  for (int r = 0; r < m.rows(); ++r)
    for (int c = 0; c < m.cols(); ++c) os << ' ' << m(r, c);
}
template <int N>
bool read_mat(std::istream& is, Eigen::Matrix<double, N, N>* m) {
  for (int r = 0; r < N; ++r)
    for (int c = 0; c < N; ++c)
      if (!(is >> (*m)(r, c))) return false;
  return true;
}

}  // namespace

void write_bundle(const ZoneBundle& b, std::ostream& os) {
  os << std::setprecision(17);
  os << "MPBUNDLE 1\n";
  os << "zone " << b.zone_id << "\n";
  os << "device " << (b.device_id.empty() ? "-" : b.device_id) << "\n";
  os << "session " << (b.session_id.empty() ? "-" : b.session_id) << "\n";
  os << "keyframes " << b.num_keyframes << "\n";
  for (const auto& o : b.odometry) {
    os << "odom " << o.delta.x << ' ' << o.delta.y << ' ' << o.delta.theta;
    write_mat(os, o.info);
    os << "\n";
  }
  for (const auto& m : b.markers) {
    os << "marker " << m.keyframe << ' ' << m.marker_id << ' ' << m.rel.x << ' ' << m.rel.y << ' '
       << m.rel.theta;
    write_mat(os, m.info);
    os << "\n";
  }
  for (const auto& c : b.corners) {
    os << "corner " << c.keyframe << ' ' << c.corner_id << ' ' << c.rel.x() << ' ' << c.rel.y();
    write_mat(os, c.info);
    os << "\n";
  }
  for (const auto& l : b.loops) {
    os << "loop " << l.kf_from << ' ' << l.kf_to << ' ' << l.rel.x << ' ' << l.rel.y << ' '
       << l.rel.theta;
    write_mat(os, l.info);
    os << "\n";
  }
  os << "end\n";
}

bool read_bundle(std::istream& is, ZoneBundle* b, std::string* error) {
  *b = ZoneBundle{};
  std::string line;
  if (!std::getline(is, line) || line.rfind("MPBUNDLE 1", 0) != 0) {
    *error = "not a MeasurePro zone bundle (v1)";
    return false;
  }
  int lineno = 1;
  while (std::getline(is, line)) {
    ++lineno;
    std::istringstream ls(line);
    std::string tag;
    if (!(ls >> tag)) continue;
    bool ok = true;
    if (tag == "end") {
      if (static_cast<int>(b->odometry.size()) != std::max(0, b->num_keyframes - 1)) {
        *error = "odometry count does not match keyframes";
        return false;
      }
      return true;
    } else if (tag == "zone") {
      ok = static_cast<bool>(ls >> b->zone_id);
    } else if (tag == "device") {
      ok = static_cast<bool>(ls >> b->device_id);
    } else if (tag == "session") {
      ok = static_cast<bool>(ls >> b->session_id);
    } else if (tag == "keyframes") {
      ok = static_cast<bool>(ls >> b->num_keyframes);
    } else if (tag == "odom") {
      KeyframeLink o;
      ok = (ls >> o.delta.x >> o.delta.y >> o.delta.theta) && read_mat<3>(ls, &o.info);
      b->odometry.push_back(o);
    } else if (tag == "marker") {
      MarkerObservation m;
      ok = (ls >> m.keyframe >> m.marker_id >> m.rel.x >> m.rel.y >> m.rel.theta) &&
           read_mat<3>(ls, &m.info);
      ok = ok && m.keyframe >= 0 && m.keyframe < b->num_keyframes;
      b->markers.push_back(m);
    } else if (tag == "corner") {
      CornerObservation c;
      ok = (ls >> c.keyframe >> c.corner_id >> c.rel.x() >> c.rel.y()) && read_mat<2>(ls, &c.info);
      ok = ok && c.keyframe >= 0 && c.keyframe < b->num_keyframes;
      b->corners.push_back(c);
    } else if (tag == "loop") {
      LoopClosureObs l;
      ok = (ls >> l.kf_from >> l.kf_to >> l.rel.x >> l.rel.y >> l.rel.theta) && read_mat<3>(ls, &l.info);
      ok = ok && l.kf_from >= 0 && l.kf_from < b->num_keyframes && l.kf_to >= 0 &&
           l.kf_to < b->num_keyframes;
      b->loops.push_back(l);
    } else {
      ok = false;
    }
    if (!ok) {
      *error = "malformed line " + std::to_string(lineno) + ": " + tag;
      return false;
    }
  }
  *error = "missing 'end'";
  return false;
}

double MergeResult::marker_distance_sigma(int a, int b) const {
  int ia = -1, ib = -1;
  for (size_t k = 0; k < marker_order.size(); ++k) {
    if (marker_order[k] == a) ia = static_cast<int>(k);
    if (marker_order[k] == b) ib = static_cast<int>(k);
  }
  if (ia < 0 || ib < 0 || ia == ib) return 0.0;
  const Vec2 d = markers.at(b).t() - markers.at(a).t();
  const Vec2 u = d / std::max(d.norm(), 1e-12);
  Eigen::VectorXd g = Eigen::VectorXd::Zero(marker_joint_cov.rows());
  g.segment<2>(3 * ib) = u;
  g.segment<2>(3 * ia) = -u;
  return std::sqrt(std::max(0.0, g.dot(marker_joint_cov * g)));
}

FloorMerger::FloorMerger(MergeParams params) : params_(params) {}
void FloorMerger::add_bundle(ZoneBundle b) { bundles_.push_back(std::move(b)); }
void FloorMerger::add_range(const AnchorRange& r) { ranges_.push_back(r); }

MergeResult FloorMerger::solve(const std::vector<int>& outline_ids) const {
  MergeResult res;
  PoseGraph g;
  std::map<int, int> marker_var, corner_var;
  std::vector<std::vector<int>> kf_var(bundles_.size());

  auto marker = [&](int id) {
    auto it = marker_var.find(id);
    if (it != marker_var.end()) return it->second;
    const int v = g.add_pose();
    marker_var[id] = v;
    return v;
  };
  auto corner = [&](int id) {
    auto it = corner_var.find(id);
    if (it != corner_var.end()) return it->second;
    const int v = g.add_point();
    corner_var[id] = v;
    return v;
  };

  bool origin_seen = false;
  for (const auto& b : bundles_) {
    for (const auto& m : b.markers) origin_seen |= m.marker_id == params_.origin_marker;
  }
  if (!origin_seen) {
    res.error = "Origin marker " + std::to_string(params_.origin_marker) + " not observed in any zone.";
    return res;
  }
  const int origin = marker(params_.origin_marker);
  g.add_prior_pose(origin, Pose2{}, Mat3::Identity() * 1e10);

  std::vector<int> calib_var(bundles_.size(), -1);
  for (size_t bi = 0; bi < bundles_.size(); ++bi) {
    const ZoneBundle& b = bundles_[bi];
    for (int k = 0; k < b.num_keyframes; ++k) kf_var[bi].push_back(g.add_pose());
    if (params_.estimate_odometry_drift) {
      calib_var[bi] = g.add_point(Vec2::Zero(), true);
      const double ss = params_.odo_scale_prior_sigma;
      const double sb = deg2rad(params_.odo_yaw_bias_prior_deg_per_m);
      g.add_prior_point(calib_var[bi], Vec2::Zero(), Vec2(1 / (ss * ss), 1 / (sb * sb)).asDiagonal());
    }
    for (int k = 0; k + 1 < b.num_keyframes && k < static_cast<int>(b.odometry.size()); ++k) {
      if (params_.estimate_odometry_drift) {
        g.add_between_calibrated(kf_var[bi][k], kf_var[bi][k + 1], calib_var[bi], b.odometry[k].delta,
                                 b.odometry[k].info);
      } else {
        g.add_between(kf_var[bi][k], kf_var[bi][k + 1], b.odometry[k].delta, b.odometry[k].info,
                      FactorKind::Odometry);
      }
    }
    for (const auto& m : b.markers) {
      g.add_between(kf_var[bi][m.keyframe], marker(m.marker_id), m.rel, m.info, FactorKind::Marker,
                    params_.marker_huber);
    }
    for (const auto& c : b.corners) {
      g.add_point_obs(kf_var[bi][c.keyframe], corner(c.corner_id), c.rel, c.info, FactorKind::Corner);
    }
    for (const auto& l : b.loops) {
      g.add_between(kf_var[bi][l.kf_from], kf_var[bi][l.kf_to], l.rel, l.info,
                    FactorKind::LoopClosure, params_.loop_huber);
    }
  }
  for (const auto& r : ranges_) {
    if (!marker_var.count(r.marker_a) || !marker_var.count(r.marker_b)) {
      res.warnings.push_back("Range between unobserved markers ignored.");
      continue;
    }
    g.add_range(marker_var[r.marker_a], marker_var[r.marker_b], r.distance, r.sigma);
  }

  if (!g.initialize()) {
    std::ostringstream os;
    os << "Zones not connected to the origin through shared anchors:";
    for (size_t bi = 0; bi < bundles_.size(); ++bi) {
      if (!kf_var[bi].empty() && !g.is_initialized(kf_var[bi][0])) os << ' ' << bundles_[bi].zone_id;
    }
    res.error = os.str();
    return res;
  }

  // Odometry-only drift at loop closure, per zone.
  for (const auto& b : bundles_) {
    ZoneDrift d;
    d.zone_id = b.zone_id;
    d.session_id = b.session_id;
    for (const auto& l : b.loops) {
      const int lo = std::min(l.kf_from, l.kf_to), hi = std::max(l.kf_from, l.kf_to);
      Pose2 chain;
      double len = 0;
      for (int k = lo; k < hi && k < static_cast<int>(b.odometry.size()); ++k) {
        chain = chain.compose(b.odometry[k].delta);
        len += b.odometry[k].delta.t().norm();
      }
      // chain = X_lo^-1 X_hi; loop rel = X_from^-1 X_to.
      const Pose2 pred = (l.kf_from == lo) ? chain : chain.inverse();
      if (len >= d.path_length) {
        d.has_loop = true;
        d.path_length = len;
        d.closure_gap_m = (pred.t() - l.rel.t()).norm();
        d.closure_gap_pct = len > 0 ? 100.0 * d.closure_gap_m / len : 0.0;
        d.closure_yaw_deg = rad2deg(std::abs(wrap_angle(pred.theta - l.rel.theta)));
      }
    }
    res.drift.push_back(d);
  }

  res.solve = g.optimize(200);
  res.chi2_per_dof = res.solve.dof > 0 ? res.solve.chi2 / res.solve.dof : 0.0;
  if (res.solve.dof > 0) {
    // Wilson-Hilferty approximation of the chi2 upper quantile.
    const double k = res.solve.dof, a = 2.0 / (9.0 * k);
    res.chi2_threshold = k * std::pow(1.0 - a + params_.chi2_z * std::sqrt(a), 3);
  }
  res.consistent = res.solve.dof <= 0 || res.solve.chi2 <= res.chi2_threshold;
  double worst = 0;
  for (FactorKind k : {FactorKind::Marker, FactorKind::Corner, FactorKind::LoopClosure, FactorKind::Range}) {
    auto it = res.solve.by_kind.find(k);
    if (it != res.solve.by_kind.end()) worst = std::max(worst, it->second.max_norm);
  }
  {
    std::ostringstream os;
    os.setf(std::ios::fixed);
    os.precision(2);
    if (!res.consistent) {
      os << "Residuals inconsistent (chi2 = " << res.solve.chi2 << " > " << res.chi2_threshold
         << ") - a marker may have moved or a loop closure is wrong; results not final.";
      res.warnings.push_back(os.str());
    }
    if (worst > params_.max_outlier_norm) {
      res.consistent = false;
      os.str("");
      os << "An anchor/corner/loop observation disagrees by " << worst
         << " sigma - check that no marker was moved; results not final.";
      res.warnings.push_back(os.str());
    }
  }
  for (size_t bi = 0; bi < bundles_.size(); ++bi) {
    if (calib_var[bi] < 0) continue;
    const Vec2 c = g.point(calib_var[bi]);
    res.drift[bi].est_scale_error = c(0);
    res.drift[bi].est_yaw_bias_deg_per_m = rad2deg(c(1));
  }

  for (const auto& [id, v] : marker_var) {
    res.markers[id] = g.pose(v);
  }
  {
    std::vector<int> mv;
    for (const auto& kv : marker_var) mv.push_back(kv.second);
    res.marker_joint_cov = g.covariance(mv);
    int k = 0;
    for (const auto& kv : marker_var) {
      res.marker_cov[kv.first] = res.marker_joint_cov.block<3, 3>(3 * k, 3 * k);
      res.marker_order.push_back(kv.first);
      ++k;
    }
  }
  for (const auto& [id, v] : corner_var) res.corners[id] = g.point(v);

  // Outline, walls and area with first-order propagation of the joint covariance.
  const int n = static_cast<int>(outline_ids.size());
  if (n >= 3) {
    std::vector<int> vars;
    for (int id : outline_ids) {
      if (!corner_var.count(id)) {
        res.error = "Outline corner " + std::to_string(id) + " was never observed.";
        return res;
      }
      vars.push_back(corner_var[id]);
      res.outline.push_back(g.point(corner_var[id]));
    }
    const Eigen::MatrixXd S = g.covariance(vars);
    const double signed_area = polygon_signed_area(res.outline);
    const double sgn = signed_area >= 0 ? 1.0 : -1.0;
    res.area = std::abs(signed_area);
    Eigen::VectorXd ga = Eigen::VectorXd::Zero(2 * n);
    for (int k = 0; k < n; ++k) {
      const Vec2& prev = res.outline[(k + n - 1) % n];
      const Vec2& next = res.outline[(k + 1) % n];
      ga(2 * k) = sgn * 0.5 * (next.y() - prev.y());
      ga(2 * k + 1) = sgn * 0.5 * (prev.x() - next.x());
    }
    res.area_sigma = std::sqrt(std::max(0.0, ga.dot(S * ga)));
    res.area_gate = gate_area(res.area, res.area_sigma, 0.0, params_.spec);
    if (!res.consistent) res.area_gate.is_final = false;
    res.all_final = res.area_gate.is_final;
    for (int k = 0; k < n; ++k) {
      const int k2 = (k + 1) % n;
      MergedWall w;
      w.from_corner = outline_ids[k];
      w.to_corner = outline_ids[k2];
      w.a = res.outline[k];
      w.b = res.outline[k2];
      const Vec2 d = w.b - w.a;
      w.length = d.norm();
      Eigen::VectorXd gl = Eigen::VectorXd::Zero(2 * n);
      const Vec2 u = d / std::max(w.length, 1e-12);
      gl.segment<2>(2 * k2) = u;
      gl.segment<2>(2 * k) = -u;
      w.sigma = std::sqrt(std::max(0.0, gl.dot(S * gl)));
      w.gate = gate_linear(w.length, w.sigma, 0.0, params_.spec);
      if (!res.consistent) w.gate.is_final = false;
      res.all_final = res.all_final && w.gate.is_final;
      res.walls.push_back(w);
    }
  }
  res.ok = true;
  return res;
}

}  // namespace mp
