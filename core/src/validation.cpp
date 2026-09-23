#include "measurepro/validation.hpp"

#include <algorithm>
#include <cmath>
#include <ostream>

namespace mp {

namespace {

ItemError make_item(std::string what, double truth, double measured, double sigma, double tol,
                    bool is_final) {
  ItemError e;
  e.what = std::move(what);
  e.truth = truth;
  e.measured = measured;
  e.sigma = sigma;
  e.abs_err = std::abs(measured - truth);
  e.pct_err = truth != 0 ? 100.0 * e.abs_err / std::abs(truth) : 0.0;
  e.tol = tol;
  e.within = e.abs_err <= tol;
  e.is_final = is_final;
  return e;
}

std::string csv_escape(const std::string& s) {
  if (s.find_first_of(",\"\n") == std::string::npos) return s;
  std::string o = "\"";
  for (char c : s) {
    if (c == '"') o += '"';
    o += c;
  }
  return o + "\"";
}

}  // namespace

SpaceReport evaluate_plan(const FloorPlan& plan, const GroundTruth& gt, const AccuracySpec& spec) {
  SpaceReport r;
  r.name = gt.name;
  r.plan_ok = plan.ok;
  r.error = plan.error;
  if (!plan.ok) return r;
  r.topology_ok = plan.walls.size() == gt.wall_lengths.size();
  if (!r.topology_ok) {
    r.error = "wall count mismatch: measured " + std::to_string(plan.walls.size()) + " vs truth " +
              std::to_string(gt.wall_lengths.size());
    // Topology errors are still reported: any 'final' value here is a gate failure.
    for (const auto& w : plan.walls) {
      ItemError e = make_item("wall " + std::to_string(w.id), 0, w.length, w.sigma,
                              linear_tolerance(w.length, spec), w.gate.is_final);
      e.within = false;
      e.pct_err = 100.0;
      r.walls.push_back(e);
    }
    if (gt.area > 0) {
      r.areas.push_back(make_item("area", gt.area, plan.area, plan.area_sigma,
                                  area_tolerance(gt.area, spec), plan.area_gate.is_final));
    }
    return r;
  }
  for (size_t k = 0; k < plan.walls.size(); ++k) {
    const auto& w = plan.walls[k];
    r.walls.push_back(make_item("wall " + std::to_string(w.id), gt.wall_lengths[k], w.length, w.sigma,
                                linear_tolerance(gt.wall_lengths[k], spec), w.gate.is_final));
  }
  if (gt.area > 0) {
    r.areas.push_back(make_item("area", gt.area, plan.area, plan.area_sigma,
                                area_tolerance(gt.area, spec), plan.area_gate.is_final));
  }
  if (gt.ceiling > 0 && plan.has_ceiling) {
    r.ceilings.push_back(make_item("ceiling", gt.ceiling, plan.ceiling_height, plan.ceiling_sigma,
                                   linear_tolerance(gt.ceiling, spec), plan.ceiling_gate.is_final));
  }
  return r;
}

int match_polygon(const std::vector<Vec2>& m, const std::vector<Vec2>& t, double max_corner_err) {
  if (m.size() != t.size() || m.empty()) return -1;
  const size_t n = m.size();
  int best = -1;
  double best_err = 1e300;
  for (size_t off = 0; off < n; ++off) {
    double worst = 0;
    for (size_t k = 0; k < n; ++k) worst = std::max(worst, (m[k] - t[(k + off) % n]).norm());
    if (worst < best_err) {
      best_err = worst;
      best = static_cast<int>(off);
    }
  }
  return best_err <= max_corner_err ? best : -1;
}

bool ground_truth_from_polygon(const FloorPlan& plan, const std::vector<Vec2>& truth, double ceiling,
                               GroundTruth* gt) {
  gt->area = polygon_area(truth);
  gt->ceiling = ceiling;
  gt->wall_lengths.clear();
  // The measured plan carries a scale error; compare shapes after removing it
  // only for the purpose of vertex correspondence.
  std::vector<Vec2> m = plan.polygon;
  Vec2 cm = Vec2::Zero(), ct = Vec2::Zero();
  for (auto& p : m) cm += p;
  for (auto& p : truth) ct += p;
  if (!m.empty()) cm /= static_cast<double>(m.size());
  if (!truth.empty()) ct /= static_cast<double>(truth.size());
  const int off = match_polygon(m, truth, 0.5 + 0.03 * std::max(cm.norm(), ct.norm()));
  if (off < 0) {
    // Keep truth order so evaluate_plan() reports the topology mismatch.
    for (size_t k = 0; k < truth.size(); ++k)
      gt->wall_lengths.push_back((truth[(k + 1) % truth.size()] - truth[k]).norm());
    return false;
  }
  const size_t n = truth.size();
  for (size_t k = 0; k < n; ++k) {
    gt->wall_lengths.push_back((truth[(k + 1 + off) % n] - truth[(k + off) % n]).norm());
  }
  return true;
}

SpaceReport evaluate_merge(const std::string& name, const MergeResult& res,
                           const std::map<int, Vec2>& gt_corners, const std::vector<int>& outline_ids,
                           const AccuracySpec& spec) {
  SpaceReport r;
  r.name = name;
  r.plan_ok = res.ok;
  r.error = res.error;
  if (!res.ok) return r;
  r.topology_ok = true;
  std::vector<Vec2> truth;
  for (int id : outline_ids) truth.push_back(gt_corners.at(id));
  for (const auto& w : res.walls) {
    const double t = (gt_corners.at(w.to_corner) - gt_corners.at(w.from_corner)).norm();
    r.walls.push_back(make_item("span " + std::to_string(w.from_corner) + "-" + std::to_string(w.to_corner),
                                t, w.length, w.sigma, linear_tolerance(t, spec), w.gate.is_final));
  }
  const double ta = polygon_area(truth);
  r.areas.push_back(make_item("area", ta, res.area, res.area_sigma, area_tolerance(ta, spec),
                              res.area_gate.is_final));
  double worst = 0;
  for (const auto& d : res.drift) worst = std::max(worst, d.closure_gap_pct);
  r.loop_drift_pct = worst;
  return r;
}

ValidationSummary summarize(const std::vector<SpaceReport>& reports) {
  ValidationSummary s;
  for (const auto& r : reports) {
    ++s.spaces;
    s.plans_ok += r.plan_ok;
    s.topology_ok += r.topology_ok;
    for (const auto& w : r.walls) {
      ++s.walls_reported;
      s.walls_within += w.within;
      s.walls_final += w.is_final;
      s.walls_false_final += w.false_final();
      s.max_wall_pct_err = std::max(s.max_wall_pct_err, w.pct_err);
      if (w.is_final) s.max_final_wall_pct_err = std::max(s.max_final_wall_pct_err, w.pct_err);
    }
    for (const auto& a : r.areas) {
      ++s.areas_reported;
      s.areas_within += a.within;
      s.areas_final += a.is_final;
      s.areas_false_final += a.false_final();
      s.max_area_pct_err = std::max(s.max_area_pct_err, a.pct_err);
    }
    for (const auto& c : r.ceilings) {
      ++s.ceil_reported;
      s.ceil_within += c.within;
      s.ceil_final += c.is_final;
      s.ceil_false_final += c.false_final();
    }
  }
  return s;
}

void write_csv(const std::vector<SpaceReport>& reports, std::ostream& os) {
  os << "space,tier,mode,plan_ok,topology_ok,item,truth_m,measured_m,sigma_m,abs_err_m,pct_err,"
        "tolerance_m,within,final,false_final,loop_drift_pct,error\n";
  auto row = [&](const SpaceReport& r, const ItemError* e) {
    os << csv_escape(r.name) << ',' << csv_escape(r.tier) << ',' << csv_escape(r.mode) << ','
       << r.plan_ok << ',' << r.topology_ok << ',';
    if (e) {
      os << csv_escape(e->what) << ',' << e->truth << ',' << e->measured << ',' << e->sigma << ','
         << e->abs_err << ',' << e->pct_err << ',' << e->tol << ',' << e->within << ',' << e->is_final
         << ',' << e->false_final();
    } else {
      os << ",,,,,,,,,";
    }
    os << ',' << r.loop_drift_pct << ',' << csv_escape(r.error) << '\n';
  };
  for (const auto& r : reports) {
    if (r.walls.empty() && r.areas.empty() && r.ceilings.empty()) row(r, nullptr);
    for (const auto& e : r.walls) row(r, &e);
    for (const auto& e : r.areas) row(r, &e);
    for (const auto& e : r.ceilings) row(r, &e);
  }
}

}  // namespace mp
