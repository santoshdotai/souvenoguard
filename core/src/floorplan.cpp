#include "measurepro/floorplan.hpp"

#include <Eigen/Cholesky>
#include <Eigen/Eigenvalues>
#include <algorithm>
#include <cmath>
#include <numeric>
#include <random>
#include <sstream>

namespace mp {

Vec2 Line2::normal() const { return Vec2(std::cos(phi), std::sin(phi)); }
Vec2 Line2::dir() const { return Vec2(-std::sin(phi), std::cos(phi)); }

bool intersect(const Line2& a, const Line2& b, Vec2* out, double min_sin) {
  const double ca = std::cos(a.phi), sa = std::sin(a.phi);
  const double cb = std::cos(b.phi), sb = std::sin(b.phi);
  const double det = ca * sb - sa * cb;  // sin(b.phi - a.phi)
  if (std::abs(det) < min_sin) return false;
  out->x() = (a.d * sb - b.d * sa) / det;
  out->y() = (ca * b.d - cb * a.d) / det;
  return true;
}

std::vector<int> FloorPlan::weak_walls() const {
  std::vector<int> w;
  for (const auto& wall : walls) {
    if (!wall.gate.is_final) w.push_back(wall.id);
  }
  return w;
}

namespace {

// A wall line fitted to points, parameterised at the point centroid so the
// angle and offset uncertainties are uncorrelated there.
struct WallFit {
  Line2 line;
  Vec2 c = Vec2::Zero();
  double var_phi = 0, var_delta = 0;
  double umin = 0, umax = 0;  // observed extent along dir() relative to c
  double zlo = 0, zhi = 0;
  std::vector<int> idx;

  Vec2 end_a() const { return c + line.dir() * umin; }
  Vec2 end_b() const { return c + line.dir() * umax; }
};

double percentile(std::vector<double> v, double q) {
  if (v.empty()) return 0;
  const size_t k = std::min(v.size() - 1, static_cast<size_t>(q * (v.size() - 1)));
  std::nth_element(v.begin(), v.begin() + k, v.end());
  return v[k];
}

// Cov over (phi, d) from (var_phi, var_delta) at centroid c.
Mat2 line_cov(double phi, const Vec2& c, double var_phi, double var_delta) {
  const Vec2 t(-std::sin(phi), std::cos(phi));
  Mat2 J;
  J << 1.0, 0.0, t.dot(c), 1.0;
  Mat2 D = Mat2::Zero();
  D(0, 0) = var_phi;
  D(1, 1) = var_delta;
  return J * D * J.transpose();
}

bool fit_wall(const std::vector<Vec3>& pts, const std::vector<int>& idx, const NoiseModel& noise,
              WallFit* out) {
  if (idx.size() < 10) return false;
  Vec2 c = Vec2::Zero();
  for (int i : idx) c += pts[i].head<2>();
  c /= static_cast<double>(idx.size());
  Mat2 S = Mat2::Zero();
  for (int i : idx) {
    const Vec2 q = pts[i].head<2>() - c;
    S.noalias() += q * q.transpose();
  }
  Eigen::SelfAdjointEigenSolver<Mat2> es(S);
  const Vec2 n = es.eigenvectors().col(0).normalized();
  WallFit f;
  f.c = c;
  f.line.phi = std::atan2(n.y(), n.x());
  f.line.d = n.dot(c);
  const Vec2 t = f.line.dir();
  const double N = static_cast<double>(idx.size());
  double su2 = 0, sr2 = 0;
  std::vector<double> us, zs;
  us.reserve(idx.size());
  zs.reserve(idx.size());
  for (int i : idx) {
    const Vec2 q = pts[i].head<2>() - c;
    const double u = t.dot(q), r = n.dot(q);
    su2 += u * u;
    sr2 += r * r;
    us.push_back(u);
    zs.push_back(pts[i].z());
  }
  const double sigma2 = sr2 / std::max(1.0, N - 2.0);
  const double neff = std::min<double>(N, noise.n_eff_max);
  f.umin = percentile(us, 0.002);
  f.umax = percentile(us, 0.998);
  f.zlo = percentile(zs, 0.01);
  f.zhi = percentile(zs, 0.99);
  const double L = std::max(0.1, f.umax - f.umin);
  f.var_delta = sigma2 / neff + noise.wall_offset_sys * noise.wall_offset_sys;
  f.var_phi = sigma2 / (su2 * neff / N) +
              2.0 * noise.wall_offset_sys * noise.wall_offset_sys / (L * L);
  f.line.cov = line_cov(f.line.phi, c, f.var_phi, f.var_delta);
  f.idx = idx;
  *out = std::move(f);
  return true;
}

struct UnionFind {
  std::vector<int> p;
  explicit UnionFind(int n) : p(n) { std::iota(p.begin(), p.end(), 0); }
  int find(int x) { return p[x] == x ? x : p[x] = find(p[x]); }
  void unite(int a, int b) { p[find(a)] = find(b); }
};

// Cyclic sequence of wall indices forming a closed ring.
using Ring = std::vector<int>;

std::vector<Vec2> ring_corners(const std::vector<Line2>& lines, bool* ok) {
  const size_t n = lines.size();
  std::vector<Vec2> v(n);
  *ok = true;
  for (size_t k = 0; k < n; ++k) {
    if (!intersect(lines[(k + n - 1) % n], lines[k], &v[k], 0.05)) *ok = false;
  }
  return v;
}

std::string fmt(double v, int prec = 2) {
  std::ostringstream os;
  os.setf(std::ios::fixed);
  os.precision(prec);
  os << v;
  return os.str();
}

}  // namespace

FloorPlanExtractor::FloorPlanExtractor(ExtractParams params) : params_(std::move(params)) {}

bool FloorPlanExtractor::build(const PointCloud& cloud, PlanModel* model, std::string* error) const {
  const auto& pts = cloud.points;
  *model = PlanModel{};
  model->scale = 1.0;
  model->scale_sigma = params_.noise.scale_sigma;

  // 1. Candidate points (segmentation removes furniture and people, §3.6).
  std::vector<int> cand;
  cand.reserve(pts.size());
  const bool labels = params_.use_labels && cloud.has_labels();
  for (size_t i = 0; i < pts.size(); ++i) {
    if (labels && (cloud.labels[i] == Label::Clutter || cloud.labels[i] == Label::Window)) continue;
    cand.push_back(static_cast<int>(i));
  }

  // 2. Planes. First measure the actual point noise on the dominant plane:
  //    if the device is noisier than its tier assumes (low light, dark or
  //    shiny surfaces) widen the inlier band and inflate every assumed
  //    systematic term, so the gate does not trust a calibration that no
  //    longer applies.
  RansacParams rp = params_.ransac;
  NoiseModel noise = params_.noise;
  double merge_offset = params_.merge_offset;
  if (noise.adaptive && !cand.empty()) {
    RansacParams probe = rp;
    probe.max_planes = 1;
    const std::vector<Plane3> first = extract_planes(pts, cand, probe);
    if (!first.empty()) {
      double sigma_hat = 0;
      double band = 4.0 * rp.dist_thresh;
      for (int pass = 0; pass < 3; ++pass) {
        std::vector<double> r;
        for (int i : cand) {
          const double d = std::abs(first[0].distance(pts[i]));
          if (d < band) r.push_back(d);
        }
        if (r.size() < 50) break;
        sigma_hat = 1.4826 * percentile(r, 0.5);
        if (4.0 * 2.5 * sigma_hat <= band) break;
        band = 4.0 * 2.5 * sigma_hat;
      }
      model->measured_point_sigma = sigma_hat;
      rp.dist_thresh = std::min(0.1, std::max(rp.dist_thresh, 2.5 * sigma_hat));
      merge_offset = std::max(merge_offset, 3.0 * sigma_hat);
      const double ratio = noise.point_sigma > 0 ? sigma_hat / noise.point_sigma : 1.0;
      if (ratio > 1.25) {
        model->noise_inflation = ratio;
        noise.wall_offset_sys *= ratio;
        noise.height_sys *= ratio;
        noise.scale_sigma *= ratio;
        model->scale_sigma = noise.scale_sigma;
        model->warnings.push_back("Depth noise " + fmt(ratio, 1) +
                                  "x above this device's calibration (low light or difficult surfaces) - "
                                  "uncertainty inflated.");
      }
    }
  }
  model->prior_scale_sigma = model->scale_sigma;
  std::vector<Plane3> planes = extract_planes(pts, cand, rp);
  if (planes.empty()) {
    *error = "No planar surfaces found - scan again with walls in view.";
    return false;
  }

  // 3. Classify.
  const double cos_h = std::cos(deg2rad(params_.vertical_tol_deg));
  const double sin_v = std::sin(deg2rad(params_.vertical_tol_deg));
  std::vector<int> horiz, vert;
  for (size_t i = 0; i < planes.size(); ++i) {
    if (std::abs(planes[i].n.z()) > cos_h) {
      if (planes[i].n.z() < 0) {
        planes[i].n = -planes[i].n;
        planes[i].d = -planes[i].d;
      }
      horiz.push_back(static_cast<int>(i));
    } else if (std::abs(planes[i].n.z()) < sin_v) {
      vert.push_back(static_cast<int>(i));
    }
  }
  if (horiz.empty()) {
    *error = "Floor not captured - tilt the phone down while scanning.";
    return false;
  }
  // Merge parallel horizontal slabs of the same surface (noisy data splits
  // them); picking the outermost slab would bias the ceiling height.
  {
    const int nh = static_cast<int>(horiz.size());
    UnionFind hu(nh);
    for (int a = 0; a < nh; ++a)
      for (int b = a + 1; b < nh; ++b)
        if (std::abs(planes[horiz[a]].d - planes[horiz[b]].d) < merge_offset) hu.unite(a, b);
    std::vector<int> merged;
    for (int a = 0; a < nh; ++a) {
      if (hu.find(a) != a) continue;
      std::vector<int> idx;
      for (int b = 0; b < nh; ++b)
        if (hu.find(b) == a) idx.insert(idx.end(), planes[horiz[b]].inliers.begin(), planes[horiz[b]].inliers.end());
      Plane3 m = fit_plane_pca(pts, idx);
      if (m.n.z() < 0) {
        m.n = -m.n;
        m.d = -m.d;
      }
      planes.push_back(std::move(m));
      merged.push_back(static_cast<int>(planes.size()) - 1);
    }
    horiz.swap(merged);
  }
  size_t max_h = 0;
  for (int i : horiz) max_h = std::max(max_h, planes[i].inliers.size());
  int floor_i = -1, ceil_i = -1;
  for (int i : horiz) {
    if (planes[i].inliers.size() < 0.3 * max_h) continue;
    if (floor_i < 0 || planes[i].centroid.z() < planes[floor_i].centroid.z()) floor_i = i;
    if (ceil_i < 0 || planes[i].centroid.z() > planes[ceil_i].centroid.z()) ceil_i = i;
  }
  if (floor_i == ceil_i) {
    double zmean = 0;
    for (int i : cand) zmean += pts[i].z();
    zmean /= std::max<size_t>(1, cand.size());
    if (planes[floor_i].centroid.z() > zmean) {
      *error = "Floor not captured - tilt the phone down while scanning.";
      return false;
    }
    ceil_i = -1;
  }
  auto plane_var = [&](const Plane3& p) {
    const double neff = std::min<double>(p.inliers.size(), noise.n_eff_max);
    return p.rms * p.rms / neff + noise.height_sys * noise.height_sys;
  };
  model->floor_z = planes[floor_i].d;
  model->floor_var = plane_var(planes[floor_i]);
  model->has_ceiling = ceil_i >= 0;
  if (model->has_ceiling) {
    model->ceil_z = planes[ceil_i].d;
    model->ceil_var = plane_var(planes[ceil_i]);
  } else {
    model->warnings.push_back("Ceiling not captured - ceiling height unavailable.");
  }

  // 4. Wall candidates: merge coplanar vertical planes, then split into
  //    connected segments along the wall.
  const int nv = static_cast<int>(vert.size());
  std::vector<double> vphi(nv), vd(nv);
  for (int k = 0; k < nv; ++k) {
    const Plane3& p = planes[vert[k]];
    const Vec2 n2 = p.n.head<2>().normalized();
    vphi[k] = std::atan2(n2.y(), n2.x());
    vd[k] = n2.dot(p.centroid.head<2>());
  }
  UnionFind uf(nv);
  for (int i = 0; i < nv; ++i) {
    for (int j = i + 1; j < nv; ++j) {
      double dphi = wrap_angle(vphi[j] - vphi[i]);
      double dj = vd[j];
      if (std::abs(dphi) > kPi / 2) {
        dphi = wrap_angle(dphi + kPi);
        dj = -dj;
      }
      if (std::abs(dphi) < deg2rad(params_.merge_angle_deg) &&
          std::abs(dj - vd[i]) < merge_offset) {
        uf.unite(i, j);
      }
    }
  }
  const double room_h = model->has_ceiling ? model->ceil_z - model->floor_z : 0.0;
  std::vector<WallFit> walls;
  int rejected_short = 0;
  for (int root = 0; root < nv; ++root) {
    if (uf.find(root) != root) continue;
    std::vector<int> idx;
    for (int k = 0; k < nv; ++k) {
      if (uf.find(k) == root) {
        idx.insert(idx.end(), planes[vert[k]].inliers.begin(), planes[vert[k]].inliers.end());
      }
    }
    WallFit whole;
    if (!fit_wall(pts, idx, noise, &whole)) continue;
    // Split into segments at density gaps along the wall. A few stray points
    // (outliers, clutter) inside an opening must not bridge it, so a bin
    // counts as occupied only above a fraction of the typical bin density.
    const Vec2 t = whole.line.dir();
    const double sbin = 0.25;
    double umin = 1e300, umax = -1e300;
    std::vector<double> uu(idx.size());
    for (size_t q = 0; q < idx.size(); ++q) {
      uu[q] = t.dot(pts[idx[q]].head<2>() - whole.c);
      umin = std::min(umin, uu[q]);
      umax = std::max(umax, uu[q]);
    }
    const int nb = std::max(1, static_cast<int>(std::ceil((umax - umin) / sbin)) + 1);
    std::vector<int> cnt(nb, 0);
    auto bin_of = [&](double u) { return std::min(nb - 1, static_cast<int>((u - umin) / sbin)); };
    for (double u : uu) ++cnt[bin_of(u)];
    std::vector<double> nz;
    for (int c : cnt)
      if (c > 0) nz.push_back(c);
    const double occ_min = std::max(3.0, 0.1 * percentile(nz, 0.5));
    const int gap_bins = std::max(1, static_cast<int>(std::ceil(params_.segment_gap / sbin)));
    std::vector<int> seg_id(nb, -1);
    int nseg = 0, empty_run = gap_bins;  // start as if after a gap
    for (int b = 0; b < nb; ++b) {
      if (cnt[b] >= occ_min) {
        if (empty_run >= gap_bins) ++nseg;
        seg_id[b] = nseg - 1;
        empty_run = 0;
      } else {
        ++empty_run;
      }
    }
    // Sparse bins inside a segment (short gaps) belong to it; bins inside
    // long gaps are dropped as outliers.
    for (int b = 0, last = -1; b < nb; ++b) {
      if (seg_id[b] >= 0) {
        for (int q = last + 1; q < b && last >= 0; ++q)
          if (seg_id[last] == seg_id[b]) seg_id[q] = seg_id[b];
        last = b;
      }
    }
    std::vector<std::vector<int>> segs(nseg);
    for (size_t q = 0; q < idx.size(); ++q) {
      const int sid = seg_id[bin_of(uu[q])];
      if (sid >= 0) segs[sid].push_back(idx[q]);
    }
    for (auto& seg : segs) {
      WallFit f;
      if (seg.size() < 50 || !fit_wall(pts, seg, noise, &f)) continue;
      const double h = f.zhi - f.zlo;
      const double need = room_h > 0 ? params_.min_wall_height_frac * room_h : 1.5;
      if (h < need || f.umax - f.umin < params_.min_wall_length) {
        ++rejected_short;
        continue;
      }
      walls.push_back(std::move(f));
    }
  }
  if (rejected_short > 0) {
    model->warnings.push_back(std::to_string(rejected_short) +
                              " vertical surface(s) ignored as furniture/low partitions.");
  }
  if (walls.size() < 3) {
    *error = "Fewer than 3 walls captured - walk the full perimeter.";
    return false;
  }

  // 5. Link segment endpoints into rings.
  const int nw = static_cast<int>(walls.size());
  struct Cand {
    double cost;
    int e, f;
  };
  std::vector<Cand> cands;
  const double min_sin = std::sin(deg2rad(20.0));
  for (int i = 0; i < nw; ++i) {
    for (int j = i + 1; j < nw; ++j) {
      if (std::abs(std::sin(walls[j].line.phi - walls[i].line.phi)) < min_sin) continue;
      Vec2 X;
      if (!intersect(walls[i].line, walls[j].line, &X)) continue;
      for (int ei = 0; ei < 2; ++ei) {
        for (int fj = 0; fj < 2; ++fj) {
          const Vec2 pe = ei ? walls[i].end_b() : walls[i].end_a();
          const Vec2 pf = fj ? walls[j].end_b() : walls[j].end_a();
          const double cost = std::max((pe - X).norm(), (pf - X).norm());
          if (cost <= params_.corner_link_max) cands.push_back({cost, 2 * i + ei, 2 * j + fj});
        }
      }
    }
  }
  std::sort(cands.begin(), cands.end(), [](const Cand& a, const Cand& b) { return a.cost < b.cost; });
  std::vector<int> link(2 * nw, -1);
  std::vector<int> wall_links(nw, 0);
  for (const Cand& c : cands) {
    if (link[c.e] >= 0 || link[c.f] >= 0) continue;
    link[c.e] = c.f;
    link[c.f] = c.e;
  }
  std::vector<Ring> rings;
  std::vector<char> visited(nw, 0);
  int dangling = 0;
  for (int w0 = 0; w0 < nw; ++w0) {
    if (visited[w0]) continue;
    Ring ring;
    int w = w0, exit_ep = 2 * w0 + 1;
    bool closed = false;
    while (true) {
      ring.push_back(w);
      visited[w] = 1;
      const int nxt = link[exit_ep];
      if (nxt < 0) break;
      const int w2 = nxt / 2;
      if (w2 == w0) {
        closed = true;
        break;
      }
      if (visited[w2]) break;
      w = w2;
      exit_ep = nxt ^ 1;
    }
    if (closed && ring.size() >= 3) {
      rings.push_back(ring);
    } else {
      // Walk the other direction too so every wall of an open chain is marked.
      int ep = link[2 * w0];
      while (ep >= 0 && !visited[ep / 2]) {
        visited[ep / 2] = 1;
        ring.push_back(ep / 2);
        ep = link[ep ^ 1];
      }
      dangling += static_cast<int>(ring.size());
    }
  }
  if (rings.empty()) {
    *error = "Outline not closed - scan the missing corners and walls (red on the overlay).";
    return false;
  }
  // Orient each ring CCW; the largest is the outer boundary.
  auto ring_lines = [&](const Ring& r) {
    std::vector<Line2> l;
    for (int w : r) l.push_back(walls[w].line);
    return l;
  };
  int outer = -1;
  double outer_area = 0;
  std::vector<double> ring_area(rings.size());
  for (size_t r = 0; r < rings.size(); ++r) {
    bool ok;
    auto v = ring_corners(ring_lines(rings[r]), &ok);
    double a = ok ? polygon_signed_area(v) : 0.0;
    if (a < 0) {
      std::reverse(rings[r].begin(), rings[r].end());
      a = -a;
    }
    ring_area[r] = a;
    if (a > outer_area) {
      outer_area = a;
      outer = static_cast<int>(r);
    }
  }
  if (outer < 0) {
    *error = "Outline geometry degenerate - rescan.";
    return false;
  }
  if (dangling > 0) {
    model->warnings.push_back(std::to_string(dangling) +
                              " wall segment(s) not connected to the outline (clutter or partial scan).");
  }
  const Ring& ring = rings[outer];
  const int n = static_cast<int>(ring.size());

  // 6. Manhattan prior, only where statistically consistent (see docs/PHYSICS_NOTES.md).
  model->manhattan_k.assign(n, 0);
  model->snapped.assign(n, false);
  if (params_.manhattan && n >= 4) {
    auto dominant = [&](const std::vector<int>& members, double* var) {
      double ss = 0, cc = 0, wsum = 0;
      for (int k : members) {
        const WallFit& f = walls[ring[k]];
        const double w = 1.0 / f.var_phi;
        ss += w * std::sin(4 * f.line.phi);
        cc += w * std::cos(4 * f.line.phi);
        wsum += w;
      }
      *var = 1.0 / wsum;
      return std::atan2(ss, cc) / 4.0;
    };
    std::vector<int> all(n);
    std::iota(all.begin(), all.end(), 0);
    double var0;
    double theta = dominant(all, &var0);
    const double window = deg2rad(params_.manhattan_window_deg);
    auto dev = [&](int k, double th, int* kk) {
      const double phi = walls[ring[k]].line.phi;
      const int m = static_cast<int>(std::lround((phi - th) / (kPi / 2)));
      *kk = m;
      return wrap_angle(phi - (th + m * kPi / 2));
    };
    std::vector<int> inwin;
    for (int k = 0; k < n; ++k) {
      int m;
      if (std::abs(dev(k, theta, &m)) <= window) inwin.push_back(k);
    }
    if (inwin.size() >= 3) {
      theta = dominant(inwin, &var0);
      std::vector<int> snap;
      for (int k : inwin) {
        int m;
        const double d = dev(k, theta, &m);
        const double s = std::sqrt(walls[ring[k]].var_phi + var0);
        if (std::abs(d) <= window && std::abs(d) <= params_.manhattan_nsigma * s) snap.push_back(k);
      }
      if (snap.size() >= 3) {
        theta = dominant(snap, &var0);
        model->manhattan_theta = theta;
        model->manhattan_var = var0;
        for (int k : snap) {
          WallFit& f = walls[ring[k]];
          int m;
          dev(k, theta, &m);
          model->manhattan_k[k] = m;
          model->snapped[k] = true;
          f.line.phi = wrap_angle(theta + m * kPi / 2);
          f.line.d = f.line.normal().dot(f.c);
          f.line.cov = line_cov(f.line.phi, f.c, var0, f.var_delta);
        }
      }
    }
  }

  for (int k = 0; k < n; ++k) {
    const WallFit& f = walls[ring[k]];
    model->lines.push_back(f.line);
    model->centroid.push_back(f.c);
    model->var_delta.push_back(f.var_delta);
    model->seg_a.push_back(f.end_a());
    model->seg_b.push_back(f.end_b());
  }
  for (size_t r = 0; r < rings.size(); ++r) {
    if (static_cast<int>(r) == outer) continue;
    auto lines = ring_lines(rings[r]);
    bool ok;
    auto v = ring_corners(lines, &ok);
    Vec2 cen = Vec2::Zero();
    for (auto& p : v) cen += p;
    cen /= static_cast<double>(v.size());
    std::vector<Line2> outer_lines = model->lines;
    bool ok2;
    auto ov = ring_corners(outer_lines, &ok2);
    if (ok && ok2 && point_in_polygon(cen, ov)) model->obstacle_rings.push_back(lines);
  }

  // 7. Openings and coverage per outer wall.
  bool ok_c;
  const std::vector<Vec2> V = ring_corners(model->lines, &ok_c);
  if (!ok_c) {
    *error = "Adjacent walls nearly parallel - a short wall between them was missed; rescan that corner.";
    return false;
  }
  model->coverage.assign(n, 0.0);
  model->openings.assign(n, {});
  for (int k = 0; k < n; ++k) {
    const WallFit& f = walls[ring[k]];
    const Vec2 A = V[k], B = V[(k + 1) % n];
    const double L = (B - A).norm();
    if (L < 1e-3) continue;
    const Vec2 dir = (B - A) / L;
    const double H = model->has_ceiling ? model->ceil_z - model->floor_z : f.zhi - model->floor_z;
    if (H <= 0.1) continue;
    const double density = f.idx.size() / (L * H);
    const double bin = std::clamp(std::sqrt(6.0 / std::max(density, 1e-6)), 0.05, 0.25);
    const int nu = std::max(1, static_cast<int>(std::ceil(L / bin)));
    const int nh = std::max(1, static_cast<int>(std::ceil(H / bin)));
    std::vector<char> occ(static_cast<size_t>(nu) * nh, 0);
    for (int i : f.idx) {
      const double u = (pts[i].head<2>() - A).dot(dir);
      const double h = pts[i].z() - model->floor_z;
      const int iu = static_cast<int>(std::floor(u / bin));
      const int ih = static_cast<int>(std::floor(h / bin));
      if (iu >= 0 && iu < nu && ih >= 0 && ih < nh) occ[static_cast<size_t>(iu) * nh + ih] = 1;
    }
    // Longest empty vertical run per column.
    std::vector<int> run_lo(nu, 0), run_hi(nu, 0);
    for (int iu = 0; iu < nu; ++iu) {
      int best_lo = 0, best_len = 0, cur_lo = 0, cur_len = 0;
      for (int ih = 0; ih < nh; ++ih) {
        if (!occ[static_cast<size_t>(iu) * nh + ih]) {
          if (cur_len == 0) cur_lo = ih;
          if (++cur_len > best_len) {
            best_len = cur_len;
            best_lo = cur_lo;
          }
        } else {
          cur_len = 0;
        }
      }
      run_lo[iu] = best_lo;
      run_hi[iu] = best_lo + best_len;
    }
    const int min_h_bins = static_cast<int>(std::ceil(0.5 / bin));
    const int min_w_bins = static_cast<int>(std::ceil(0.5 / bin));
    std::vector<char> in_opening(static_cast<size_t>(nu) * nh, 0);
    int iu = 0;
    while (iu < nu) {
      if (run_hi[iu] - run_lo[iu] < min_h_bins) {
        ++iu;
        continue;
      }
      int lo = run_lo[iu], hi = run_hi[iu], ju = iu + 1;
      while (ju < nu) {
        const int nlo = std::max(lo, run_lo[ju]), nhi = std::min(hi, run_hi[ju]);
        if (nhi - nlo < min_h_bins) break;
        lo = nlo;
        hi = nhi;
        ++ju;
      }
      if (ju - iu >= min_w_bins) {
        Opening o;
        o.u0 = iu * bin;
        o.u1 = std::min(L, ju * bin);
        o.bottom = lo * bin;
        o.top = std::min(H, hi * bin);
        // Refine the jambs from the raw points: nearest wall point on each
        // side within the opening's height band (bin-level -> point-level).
        {
          const double band_lo = o.bottom + bin, band_hi = o.top - bin;
          double left = o.u0 - bin, right = o.u1 + bin;
          bool hl = false, hr = false;
          for (int i : f.idx) {
            const double h = pts[i].z() - model->floor_z;
            if (h < band_lo || h > band_hi) continue;
            const double u = (pts[i].head<2>() - A).dot(dir);
            if (u <= o.u0 + 0.5 * bin && u >= o.u0 - 1.5 * bin) {
              if (!hl || u > left) left = u;
              hl = true;
            }
            if (u >= o.u1 - 0.5 * bin && u <= o.u1 + 1.5 * bin) {
              if (!hr || u < right) right = u;
              hr = true;
            }
          }
          o.u0 = hl ? std::max(0.0, left) : std::max(0.0, o.u0 - 0.5 * bin);
          o.u1 = hr ? std::min(L, right) : std::min(L, o.u1 + 0.5 * bin);
        }
        if (o.bottom <= 1.5 * bin && o.top >= 1.8) {
          o.type = Opening::Type::Door;
        } else if (o.bottom >= 0.3 && o.top - o.bottom >= 0.5) {
          o.type = Opening::Type::Window;
        } else {
          o.type = Opening::Type::Occluded;
        }
        if (o.type != Opening::Type::Occluded) {
          for (int a = iu; a < ju; ++a) {
            for (int b = lo; b < hi; ++b) in_opening[static_cast<size_t>(a) * nh + b] = 1;
          }
        }
        model->openings[k].push_back(o);
      }
      iu = ju;
    }
    size_t tot = 0, hit = 0;
    for (size_t q = 0; q < occ.size(); ++q) {
      if (in_opening[q]) continue;
      ++tot;
      hit += occ[q];
    }
    model->coverage[k] = tot ? static_cast<double>(hit) / tot : 0.0;
  }
  return true;
}

FloorPlan FloorPlanExtractor::evaluate(const PlanModel& m) const {
  FloorPlan fp;
  fp.warnings = m.warnings;
  fp.scale = m.scale;
  fp.scale_sigma = m.scale_sigma;
  const int n = static_cast<int>(m.lines.size());
  if (n < 3) {
    fp.error = "Plan has fewer than 3 walls.";
    return fp;
  }
  bool ok;
  std::vector<Vec2> V = ring_corners(m.lines, &ok);
  if (!ok) {
    fp.error = "Adjacent walls nearly parallel - rescan that corner.";
    return fp;
  }
  const double s = m.scale;
  std::vector<double> L0(n);
  for (int k = 0; k < n; ++k) L0[k] = s * (V[(k + 1) % n] - V[k]).norm();
  std::vector<Vec2> Vs(n);
  for (int k = 0; k < n; ++k) Vs[k] = s * V[k];
  const double A0 = polygon_area(Vs);
  const double H0 = m.has_ceiling ? s * (m.ceil_z - m.floor_z) : 0.0;

  // Monte-Carlo propagation.
  std::mt19937_64 rng(params_.seed);
  std::normal_distribution<double> N01(0.0, 1.0);
  std::vector<Eigen::LLT<Mat2>> chol;
  chol.reserve(n);
  for (int k = 0; k < n; ++k) chol.emplace_back(m.lines[k].cov + 1e-18 * Mat2::Identity());
  std::vector<double> sumL(n, 0), sumL2(n, 0);
  double sumA = 0, sumA2 = 0, sumH = 0, sumH2 = 0;
  int valid = 0, invalid = 0;
  std::vector<Line2> ls(n);
  std::vector<Vec2> vs;
  const bool any_snap = std::any_of(m.snapped.begin(), m.snapped.end(), [](bool b) { return b; });
  for (int it = 0; it < params_.mc_samples; ++it) {
    const double theta = m.manhattan_theta + (any_snap ? std::sqrt(m.manhattan_var) * N01(rng) : 0.0);
    for (int k = 0; k < n; ++k) {
      if (k < static_cast<int>(m.snapped.size()) && m.snapped[k]) {
        ls[k].phi = theta + m.manhattan_k[k] * kPi / 2;
        ls[k].d = ls[k].normal().dot(m.centroid[k]) + std::sqrt(m.var_delta[k]) * N01(rng);
      } else {
        const Vec2 z(N01(rng), N01(rng));
        const Vec2 dv = chol[k].matrixL() * z;
        ls[k].phi = m.lines[k].phi + dv(0);
        ls[k].d = m.lines[k].d + dv(1);
      }
    }
    bool okv;
    vs = ring_corners(ls, &okv);
    if (!okv) {
      ++invalid;
      continue;
    }
    const double sc = s + m.scale_sigma * N01(rng);
    for (int k = 0; k < n; ++k) {
      const double l = sc * (vs[(k + 1) % n] - vs[k]).norm();
      sumL[k] += l;
      sumL2[k] += l * l;
    }
    const double a = sc * sc * polygon_area(vs);
    sumA += a;
    sumA2 += a * a;
    if (m.has_ceiling) {
      const double h = sc * (m.ceil_z + std::sqrt(m.ceil_var) * N01(rng) -
                             (m.floor_z + std::sqrt(m.floor_var) * N01(rng)));
      sumH += h;
      sumH2 += h * h;
    }
    ++valid;
  }
  if (valid < 10) {
    fp.error = "Geometry unstable under measurement noise - rescan.";
    return fp;
  }
  auto stats = [&](double sum, double sum2, double nominal, double* sigma, double* bias) {
    const double mean = sum / valid;
    *sigma = std::sqrt(std::max(0.0, sum2 / valid - mean * mean));
    *bias = mean - nominal;
  };
  const bool unstable = invalid > 0.001 * params_.mc_samples;
  if (unstable) fp.warnings.push_back("Some corners are poorly conditioned (near-parallel walls).");

  fp.polygon = Vs;
  bool any_corner_gap = false;
  for (int k = 0; k < n; ++k) {
    WallResult w;
    w.id = k;
    w.start = Vs[k];
    w.end = Vs[(k + 1) % n];
    w.length = L0[k];
    stats(sumL[k], sumL2[k], L0[k], &w.sigma, &w.bias);
    w.gate = gate_linear(w.length, w.sigma, w.bias, params_.spec);
    w.snapped = k < static_cast<int>(m.snapped.size()) && m.snapped[k];
    w.coverage = k < static_cast<int>(m.coverage.size()) ? m.coverage[k] : 0.0;
    if (k < static_cast<int>(m.openings.size())) {
      for (Opening o : m.openings[k]) {
        o.u0 *= s;
        o.u1 *= s;
        o.bottom *= s;
        o.top *= s;
        w.openings.push_back(o);
      }
    }
    // Were both corners actually observed (not extrapolated)?
    const Vec2& a = m.seg_a[k];
    const Vec2& b = m.seg_b[k];
    const Vec2& c0 = V[k];
    const Vec2& c1 = V[(k + 1) % n];
    const double g0 = std::min((a - c0).norm(), (b - c0).norm());
    const double g1 = std::min((a - c1).norm(), (b - c1).norm());
    if (g0 > params_.corner_gap_max || g1 > params_.corner_gap_max) {
      w.corner_unobserved = true;
      any_corner_gap = true;
    }
    fp.walls.push_back(w);
  }
  // An unobserved corner also taints the neighbouring wall sharing it.
  for (int k = 0; k < n; ++k) {
    const Vec2& c0 = V[k];
    const double g = std::min((m.seg_a[k] - c0).norm(), (m.seg_b[k] - c0).norm());
    if (g > params_.corner_gap_max) fp.walls[(k + n - 1) % n].corner_unobserved = true;
    const Vec2& c1 = V[(k + 1) % n];
    const double g1 = std::min((m.seg_a[k] - c1).norm(), (m.seg_b[k] - c1).norm());
    if (g1 > params_.corner_gap_max) fp.walls[(k + 1) % n].corner_unobserved = true;
  }
  for (auto& w : fp.walls) {
    if (w.corner_unobserved || unstable || m.verification_inconsistent) w.gate.is_final = false;
  }
  if (any_corner_gap) {
    fp.warnings.push_back("One or more corners were not observed (extrapolated > " +
                          fmt(params_.corner_gap_max * 100, 0) + " cm) - rescan highlighted walls.");
  }

  fp.area = A0;
  stats(sumA, sumA2, A0, &fp.area_sigma, &fp.area_bias);
  fp.area_gate = gate_area(A0, fp.area_sigma, fp.area_bias, params_.spec);
  if (any_corner_gap || unstable || m.verification_inconsistent) fp.area_gate.is_final = false;

  fp.has_ceiling = m.has_ceiling;
  if (m.has_ceiling) {
    fp.ceiling_height = H0;
    double hb;
    stats(sumH, sumH2, H0, &fp.ceiling_sigma, &hb);
    fp.ceiling_gate = gate_linear(H0, fp.ceiling_sigma, hb, params_.spec);
    if (m.verification_inconsistent) fp.ceiling_gate.is_final = false;
  }

  for (const auto& ring : m.obstacle_rings) {
    bool ok2;
    auto v = ring_corners(ring, &ok2);
    if (!ok2) continue;
    for (auto& p : v) p *= s;
    fp.obstacles.push_back(v);
  }

  fp.all_final = fp.area_gate.is_final && fp.has_ceiling && fp.ceiling_gate.is_final;
  for (const auto& w : fp.walls) fp.all_final = fp.all_final && w.gate.is_final;
  fp.ok = true;
  return fp;
}

FloorPlan FloorPlanExtractor::extract(const PointCloud& cloud, PlanModel* model_out) const {
  PlanModel m;
  std::string err;
  if (!build(cloud, &m, &err)) {
    FloorPlan fp;
    fp.error = err;
    fp.warnings = m.warnings;
    if (model_out) *model_out = std::move(m);
    return fp;
  }
  FloorPlan fp = evaluate(m);
  if (model_out) *model_out = std::move(m);
  return fp;
}

FloorPlan FloorPlanExtractor::apply_verification(PlanModel* model, int wall_index, double measured_m,
                                                 double sigma_m) const {
  const int n = static_cast<int>(model->lines.size());
  if (wall_index < 0 || wall_index >= n || !(measured_m > 0) || !(sigma_m >= 0)) {
    FloorPlan fp = evaluate(*model);
    fp.warnings.push_back("Verification ignored: invalid wall or measurement.");
    return fp;
  }
  // Geometry-only uncertainty of that wall (no scale term).
  PlanModel geo = *model;
  geo.scale = 1.0;
  geo.scale_sigma = 0.0;
  geo.verification_inconsistent = false;
  const FloorPlan g = evaluate(geo);
  if (!g.ok) return g;
  const double Lest = g.walls[wall_index].length;
  const double sg = g.walls[wall_index].sigma;
  const double new_scale = measured_m / Lest;
  const double new_sigma =
      std::sqrt(std::pow(sigma_m / measured_m, 2) + std::pow(sg / Lest, 2));

  // Consistency with the scan's own scale (1.0 +/- prior), not with any
  // earlier verification, so a mistyped first entry can be corrected.
  const double prior_sigma = std::hypot(model->prior_scale_sigma, sg / Lest);
  const double disagreement = new_scale - 1.0;
  model->warnings.erase(std::remove_if(model->warnings.begin(), model->warnings.end(),
                                       [](const std::string& w) { return w.rfind("Verification", 0) == 0; }),
                        model->warnings.end());
  model->verification_inconsistent = false;
  if (std::abs(disagreement) > 4.0 * prior_sigma) {
    model->warnings.push_back("Verification differs from scan by " + fmt(100 * disagreement, 2) +
                              "% (> 4 sigma) - check the measurement and wall choice, or rescan.");
    model->verification_inconsistent = true;
  }
  model->scale = new_scale;
  model->scale_sigma = new_sigma;
  return evaluate(*model);
}

}  // namespace mp
