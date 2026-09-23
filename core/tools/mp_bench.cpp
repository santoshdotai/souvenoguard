// mp_bench — synthetic §8 validation run.
//
// Rooms : standard_room_suite() x tiers A/B/C x seeds, each evaluated
//         "scan" (no reference) and "scan+verify" (one laser measurement on
//         the longest wall, +/- 1.5 mm), plus two stress runs where the
//         truth is worse than the solver's model: (a) every error term 2x
//         (detectable: the point noise rises), (b) only the systematic terms
//         2x (undetectable from one scan: shows why §8 calibration matters).
// Floors: 10k / 50k / 1 lakh sq ft, zoned, merged through anchors, plus a
//         stress run with 2x odometry/marker noise vs the model.
//
// Output: <out>/rooms.csv, <out>/floors.csv, <out>/summary.md (also stdout).
//
// Synthetic results only prove the pipeline is self-consistent under the
// assumed error model (tiers.hpp). They are NOT evidence of real-world
// accuracy; §8 requires physical ground truth.

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <map>
#include <random>
#include <sstream>
#include <string>
#include <sys/stat.h>

#include "measurepro/floor_merge.hpp"
#include "measurepro/floorplan.hpp"
#include "measurepro/synthetic.hpp"
#include "measurepro/validation.hpp"

using namespace mp;

namespace {

struct Group {
  std::string suite, tier, mode;
  std::vector<SpaceReport> reports;
};

std::string pct(int a, int b) {
  if (b == 0) return "-";
  char buf[32];
  std::snprintf(buf, sizeof(buf), "%.1f%%", 100.0 * a / b);
  return buf;
}
std::string f2(double v) {
  char buf[32];
  std::snprintf(buf, sizeof(buf), "%.2f", v);
  return buf;
}

void table(std::ostream& o, const std::vector<Group>& groups) {
  o << "| suite | tier | mode | spaces | plan ok | topology ok | walls | walls within tol | walls final | "
       "**false-final walls** | areas within tol | areas final | **false-final areas** | ceilings final | "
       "**false-final ceilings** | max wall err | max final-wall err |\n";
  o << "|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|\n";
  for (const auto& g : groups) {
    const ValidationSummary s = summarize(g.reports);
    o << "| " << g.suite << " | " << g.tier << " | " << g.mode << " | " << s.spaces << " | " << s.plans_ok
      << " | " << s.topology_ok << " | " << s.walls_reported << " | " << pct(s.walls_within, s.walls_reported)
      << " | " << pct(s.walls_final, s.walls_reported) << " | **" << s.walls_false_final << "** | "
      << pct(s.areas_within, s.areas_reported) << " | " << pct(s.areas_final, s.areas_reported) << " | **"
      << s.areas_false_final << "** | " << pct(s.ceil_final, s.ceil_reported) << " | **" << s.ceil_false_final
      << "** | " << f2(s.max_wall_pct_err) << "% | " << f2(s.max_final_wall_pct_err) << "% |\n";
  }
}

SpaceReport room_report(const FloorPlan& plan, const SynthRoomSample& s, const SynthRoomSpec& spec,
                        const AccuracySpec& acc, GroundTruth* gt_out, bool* matched) {
  GroundTruth gt;
  gt.name = spec.name;
  *matched = false;
  if (plan.ok) {
    *matched = ground_truth_from_polygon(plan, s.gt_polygon, spec.ceiling, &gt);
    if (!*matched) gt.wall_lengths.clear();  // forces a topology-mismatch report
  }
  SpaceReport r = evaluate_plan(plan, gt, acc);
  if (plan.ok && !*matched) r.error = "polygon does not match ground truth (wrong topology)";
  if (gt_out) *gt_out = gt;
  return r;
}

}  // namespace

int main(int argc, char** argv) {
  int seeds = 3;
  int floor_seeds = 3;
  std::string out = "bench_out";
  AccuracySpec acc;
  for (int i = 1; i < argc; ++i) {
    std::string a = argv[i];
    if (a == "--seeds" && i + 1 < argc) seeds = std::atoi(argv[++i]);
    else if (a == "--confidence" && i + 1 < argc) acc.required_confidence = std::atof(argv[++i]);
    else if (a == "--sigma-inflation" && i + 1 < argc) acc.sigma_inflation = std::atof(argv[++i]);
    else if (a == "--floor-seeds" && i + 1 < argc) floor_seeds = std::atoi(argv[++i]);
    else if (a == "--out" && i + 1 < argc) out = argv[++i];
    else {
      std::fprintf(stderr,
                   "usage: mp_bench [--seeds N] [--floor-seeds N] [--out DIR] [--confidence 0.99] "
                   "[--sigma-inflation 1.0]\n");
      return 2;
    }
  }
  mkdir(out.c_str(), 0755);
  const auto t0 = std::chrono::steady_clock::now();
  const auto suite = standard_room_suite();
  std::vector<Group> groups;
  std::vector<SpaceReport> all_rooms;

  // truth_mult scales every true error term; bias_mult scales only the
  // systematic ones (point noise stays nominal, so it cannot be detected).
  auto run_rooms = [&](DeviceTier tier, double truth_mult, double bias_mult, const std::string& suite_name) {
    Group scan{suite_name, tier_name(tier), "scan", {}};
    Group ver{suite_name, tier_name(tier), "scan+verify", {}};
    ExtractParams params = extract_params_for_tier(tier);
    params.spec = acc;
    const FloorPlanExtractor ex(params);
    std::mt19937_64 laser_rng(777);
    std::normal_distribution<double> laser(0.0, 0.0015);
    for (const auto& spec : suite) {
      for (int seed = 0; seed < seeds; ++seed) {
        SensorSim sensor{tier_assumptions(tier), true};
        sensor.a.point_sigma *= truth_mult;
        sensor.a.wall_bias_sigma *= truth_mult * bias_mult;
        sensor.a.height_bias_sigma *= truth_mult * bias_mult;
        sensor.a.scale_sigma *= truth_mult * bias_mult;
        const uint64_t s = 1000 * static_cast<uint64_t>(tier) + 17 * seed + std::hash<std::string>{}(spec.name) % 1000;
        const SynthRoomSample sample = synthesize_room(spec, sensor, s);
        PlanModel model;
        const FloorPlan plan = ex.extract(sample.cloud, &model);
        GroundTruth gt;
        bool matched;
        SpaceReport r = room_report(plan, sample, spec, acc, &gt, &matched);
        r.name = spec.name + "#" + std::to_string(seed);
        r.tier = scan.tier;
        r.mode = scan.mode;
        scan.reports.push_back(r);

        SpaceReport rv;
        if (plan.ok && matched) {
          const int longest = static_cast<int>(std::max_element(gt.wall_lengths.begin(), gt.wall_lengths.end()) -
                                               gt.wall_lengths.begin());
          const FloorPlan pv =
              ex.apply_verification(&model, longest, gt.wall_lengths[longest] + laser(laser_rng), 0.0015);
          rv = evaluate_plan(pv, gt, acc);
        } else {
          rv = r;  // cannot verify a plan that failed; same outcome
        }
        rv.name = r.name;
        rv.tier = ver.tier;
        rv.mode = ver.mode;
        ver.reports.push_back(rv);
      }
    }
    for (auto* g : {&scan, &ver}) {
      for (auto& r : g->reports) {
        SpaceReport c = r;
        c.mode = g->suite + "/" + g->mode;
        all_rooms.push_back(c);
      }
      groups.push_back(*g);
    }
  };

  for (DeviceTier t : {DeviceTier::A, DeviceTier::B, DeviceTier::C}) run_rooms(t, 1.0, 1.0, "rooms");
  for (DeviceTier t : {DeviceTier::A, DeviceTier::B, DeviceTier::C})
    run_rooms(t, 2.0, 1.0, "stress: all true noise 2x model");
  for (DeviceTier t : {DeviceTier::A, DeviceTier::B, DeviceTier::C})
    run_rooms(t, 1.0, 2.0, "stress: true bias 2x model, point noise nominal");
  const auto t1 = std::chrono::steady_clock::now();

  // Floors.
  std::vector<SpaceReport> all_floors;
  std::ostringstream floor_table;
  floor_table << "| floor | seed | zones | anchors | keyframes | loop-closure drift (odometry only, worst zone) | "
                 "chi2 / threshold | consistent | spans final | false-final spans | max span err | area err | "
                 "area sigma | area final | solve time |\n|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|\n";
  auto run_floors = [&](double mismatch, const std::string& suite_name) {
    Group g{suite_name, "markers + 1 laser", "merge", {}};
    for (double sqft : {10000.0, 50000.0, 100000.0}) {
      for (int seed = 0; seed < floor_seeds; ++seed) {
        FloorSimParams p;
        p.outline = rectangle_outline(sqft / kSqftPerM2, 1.6);
        p.seed = 100 + seed + static_cast<uint64_t>(sqft);
        p.model_mismatch = mismatch;
        const FloorSimResult sim = simulate_floor(p);
        MergeParams mp_params;
        mp_params.spec = acc;
        FloorMerger m(mp_params);
        for (const auto& b : sim.bundles) m.add_bundle(b);
        for (const auto& r : sim.ranges) m.add_range(r);
        const auto s0 = std::chrono::steady_clock::now();
        const MergeResult res = m.solve(sim.outline_ids);
        const double secs = std::chrono::duration<double>(std::chrono::steady_clock::now() - s0).count();
        char name[64];
        std::snprintf(name, sizeof(name), "%gk_sqft#%d", sqft / 1000, seed);
        SpaceReport r = evaluate_merge(name, res, sim.gt_corners, sim.outline_ids, acc);
        r.tier = g.tier;
        r.mode = suite_name;
        g.reports.push_back(r);
        all_floors.push_back(r);
        int kfs = 0;
        for (const auto& b : sim.bundles) kfs += b.num_keyframes;
        const ValidationSummary vs = summarize({r});
        double drift = 0;
        for (const auto& d : res.drift) drift = std::max(drift, d.closure_gap_pct);
        floor_table << "| " << name << (mismatch > 1 ? " (2x noise)" : "") << " | " << seed << " | "
                    << sim.plan.zones.size() << " | " << sim.plan.anchors.size() << " | " << kfs << " | "
                    << f2(drift) << "% | " << f2(res.solve.chi2) << " / " << f2(res.chi2_threshold) << " | "
                    << (res.consistent ? "yes" : "no") << " | " << vs.walls_final << "/" << vs.walls_reported
                    << " | " << vs.walls_false_final << " | " << f2(vs.max_wall_pct_err) << "% | "
                    << (r.areas.empty() ? "-" : f2(r.areas[0].pct_err) + "%") << " | "
                    << (r.areas.empty() ? "-" : f2(r.areas[0].sigma) + " m2") << " | "
                    << (r.areas.empty() ? "-" : (r.areas[0].is_final ? "yes" : "no")) << " | " << f2(secs)
                    << " s |\n";
      }
    }
    groups.push_back(g);
  };
  run_floors(1.0, "floors");
  run_floors(2.0, "stress: floors, true noise 2x model");
  const auto t2 = std::chrono::steady_clock::now();

  {
    std::ofstream f(out + "/rooms.csv");
    write_csv(all_rooms, f);
  }
  {
    std::ofstream f(out + "/floors.csv");
    write_csv(all_floors, f);
  }
  std::ostringstream md;
  md << "# MeasurePro core — synthetic validation (§8, synthetic only)\n\n";
  md << "Accuracy definition: linear error <= max(1% of span, 2 cm); area error <= 1%. "
        "A value is *final* only if its propagated confidence of being within tolerance is >= "
     << f2(100 * acc.required_confidence) << "% (sigma inflation " << f2(acc.sigma_inflation) << "x).\n\n";
  md << "**Synthetic data only.** Noise models come from `tiers.hpp` assumptions; the simulator and the solver "
        "share them (except in the stress rows). These numbers show the pipeline and the gate are "
        "self-consistent. They are not a real-world accuracy result, and they do not support any 99% claim.\n\n";
  md << "Rooms: " << suite.size() << " layouts x " << seeds << " seeds per tier. Floors: 10k / 50k / 1 lakh sq ft x "
     << floor_seeds << " seeds.\n\n";
  md << "## Summary\n\n";
  table(md, groups);
  md << "\n*false-final* = shown as final but actually outside tolerance. §8.4 needs this to be zero.\n\n";
  md << "## Floors\n\n" << floor_table.str();
  md << "\nRuntime: rooms " << f2(std::chrono::duration<double>(t1 - t0).count()) << " s, floors "
     << f2(std::chrono::duration<double>(t2 - t1).count()) << " s (single thread, this machine).\n";
  {
    std::ofstream f(out + "/summary.md");
    f << md.str();
  }
  std::cout << md.str();
  return 0;
}
