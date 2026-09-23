#include "measurepro/pose_graph.hpp"

#include <Eigen/Sparse>
#include <Eigen/SparseCholesky>
#include <cmath>
#include <deque>
#include <limits>
#include <stdexcept>

namespace mp {

const char* factor_kind_name(FactorKind k) {
  switch (k) {
    case FactorKind::Prior: return "prior";
    case FactorKind::Odometry: return "odometry";
    case FactorKind::LoopClosure: return "loop_closure";
    case FactorKind::Marker: return "marker";
    case FactorKind::Corner: return "corner";
    case FactorKind::Range: return "range";
  }
  return "unknown";
}

Pose2 Pose2::compose(const Pose2& o) const {
  const double c = std::cos(theta), s = std::sin(theta);
  return {x + c * o.x - s * o.y, y + s * o.x + c * o.y, wrap_angle(theta + o.theta)};
}
Pose2 Pose2::inverse() const {
  const double c = std::cos(theta), s = std::sin(theta);
  return {-(c * x + s * y), -(-s * x + c * y), wrap_angle(-theta)};
}
Pose2 Pose2::between(const Pose2& o) const { return inverse().compose(o); }
Vec2 Pose2::transform(const Vec2& p) const {
  const double c = std::cos(theta), s = std::sin(theta);
  return Vec2(x + c * p.x() - s * p.y(), y + s * p.x() + c * p.y());
}
Vec2 Pose2::inverse_transform(const Vec2& p) const {
  const double c = std::cos(theta), s = std::sin(theta);
  const Vec2 d = p - t();
  return Vec2(c * d.x() + s * d.y(), -s * d.x() + c * d.y());
}

namespace {

enum class FType { PriorPose, PriorPoint, Between, BetweenCalib, PointObs, Range };

struct Factor {
  FType type;
  FactorKind kind;
  std::vector<int> vars;
  Eigen::VectorXd z;
  Eigen::MatrixXd info;
  double huber = 0.0;
};

}  // namespace

struct PoseGraph::Impl {
  std::vector<Eigen::VectorXd> x;
  std::vector<bool> pose_var;
  std::vector<bool> init;
  std::vector<Factor> factors;
  std::vector<int> offset;
  int total_dim = 0;

  int dim(int v) const { return pose_var[v] ? 3 : 2; }

  void compute_offsets() {
    offset.resize(x.size());
    total_dim = 0;
    for (size_t v = 0; v < x.size(); ++v) {
      offset[v] = total_dim;
      total_dim += dim(static_cast<int>(v));
    }
  }

  static Pose2 P(const Eigen::VectorXd& v) { return {v(0), v(1), v(2)}; }

  Eigen::VectorXd residual(const Factor& f, const std::vector<const Eigen::VectorXd*>& xs) const {
    switch (f.type) {
      case FType::PriorPose: {
        Eigen::VectorXd e(3);
        e << (*xs[0])(0) - f.z(0), (*xs[0])(1) - f.z(1), wrap_angle((*xs[0])(2) - f.z(2));
        return e;
      }
      case FType::PriorPoint:
        return *xs[0] - f.z;
      case FType::Between: {
        const Pose2 pr = P(*xs[0]).between(P(*xs[1]));
        Eigen::VectorXd e(3);
        e << pr.x - f.z(0), pr.y - f.z(1), wrap_angle(pr.theta - f.z(2));
        return e;
      }
      case FType::BetweenCalib: {
        const Pose2 pr = P(*xs[0]).between(P(*xs[1]));
        const double se = (*xs[2])(0), yb = (*xs[2])(1);
        Eigen::VectorXd e(3);
        e << pr.x * (1 + se) - f.z(0), pr.y * (1 + se) - f.z(1),
            wrap_angle(pr.theta + yb * f.z.head<2>().norm() - f.z(2));
        return e;
      }
      case FType::PointObs: {
        const Vec2 p = P(*xs[0]).inverse_transform(xs[1]->head<2>());
        return p - f.z.head<2>();
      }
      case FType::Range: {
        Eigen::VectorXd e(1);
        e(0) = (xs[0]->head<2>() - xs[1]->head<2>()).norm() - f.z(0);
        return e;
      }
    }
    return {};
  }

  void linearize(const Factor& f, Eigen::VectorXd* e, Eigen::MatrixXd* J) const {
    std::vector<Eigen::VectorXd> local;
    local.reserve(f.vars.size());
    for (int v : f.vars) local.push_back(x[v]);
    std::vector<const Eigen::VectorXd*> ptr;
    for (auto& l : local) ptr.push_back(&l);
    *e = residual(f, ptr);
    int cols = 0;
    for (int v : f.vars) cols += dim(v);
    J->resize(e->size(), cols);
    const double h = 1e-6;
    int c = 0;
    for (size_t k = 0; k < f.vars.size(); ++k) {
      for (int d = 0; d < dim(f.vars[k]); ++d, ++c) {
        const double orig = local[k](d);
        local[k](d) = orig + h;
        Eigen::VectorXd ep = residual(f, ptr);
        local[k](d) = orig - h;
        Eigen::VectorXd em = residual(f, ptr);
        local[k](d) = orig;
        Eigen::VectorXd diff = ep - em;
        if (f.type == FType::PriorPose || f.type == FType::Between || f.type == FType::BetweenCalib)
          diff(2) = wrap_angle(diff(2));
        J->col(c) = diff / (2 * h);
      }
    }
  }

  static double robust_weight(double s, double delta) {
    if (delta <= 0 || s <= delta) return 1.0;
    return delta / s;
  }
  static double robust_cost(double s2, double delta) {
    if (delta <= 0) return s2;
    const double s = std::sqrt(s2);
    return s <= delta ? s2 : 2 * delta * s - delta * delta;
  }

  double cost(const std::vector<Eigen::VectorXd>& xs) const {
    double c = 0;
    for (const auto& f : factors) {
      std::vector<const Eigen::VectorXd*> ptr;
      for (int v : f.vars) ptr.push_back(&xs[v]);
      const Eigen::VectorXd e = residual(f, ptr);
      c += robust_cost(e.dot(f.info * e), f.huber);
    }
    return 0.5 * c;
  }

  void build(Eigen::SparseMatrix<double>* H, Eigen::VectorXd* b) const {
    std::vector<Eigen::Triplet<double>> trip;
    b->setZero(total_dim);
    Eigen::VectorXd e;
    Eigen::MatrixXd J;
    for (const auto& f : factors) {
      linearize(f, &e, &J);
      const double s = std::sqrt(std::max(0.0, e.dot(f.info * e)));
      const double w = robust_weight(s, f.huber);
      const Eigen::MatrixXd JtO = J.transpose() * f.info * w;
      const Eigen::MatrixXd Hf = JtO * J;
      const Eigen::VectorXd bf = JtO * e;
      int ci = 0;
      for (size_t a = 0; a < f.vars.size(); ++a) {
        const int va = f.vars[a], da = dim(va);
        b->segment(offset[va], da) += bf.segment(ci, da);
        int cj = 0;
        for (size_t bb = 0; bb < f.vars.size(); ++bb) {
          const int vb = f.vars[bb], db = dim(vb);
          for (int r = 0; r < da; ++r)
            for (int q = 0; q < db; ++q)
              trip.emplace_back(offset[va] + r, offset[vb] + q, Hf(ci + r, cj + q));
          cj += db;
        }
        ci += da;
      }
    }
    H->resize(total_dim, total_dim);
    H->setFromTriplets(trip.begin(), trip.end());
  }

  void apply(std::vector<Eigen::VectorXd>* xs, const Eigen::VectorXd& dx) const {
    for (size_t v = 0; v < xs->size(); ++v) {
      (*xs)[v] += dx.segment(offset[v], dim(static_cast<int>(v)));
      if (pose_var[v]) (*xs)[v](2) = wrap_angle((*xs)[v](2));
    }
  }

  int add_factor(Factor f) {
    for (int v : f.vars) {
      if (v < 0 || v >= static_cast<int>(x.size())) throw std::out_of_range("PoseGraph: bad variable id");
    }
    factors.push_back(std::move(f));
    return static_cast<int>(factors.size()) - 1;
  }
};

PoseGraph::PoseGraph() : impl_(new Impl) {}
PoseGraph::~PoseGraph() = default;
PoseGraph::PoseGraph(PoseGraph&&) noexcept = default;
PoseGraph& PoseGraph::operator=(PoseGraph&&) noexcept = default;

int PoseGraph::add_pose(const Pose2& p, bool initialized) {
  impl_->x.push_back(p.vec());
  impl_->pose_var.push_back(true);
  impl_->init.push_back(initialized);
  return static_cast<int>(impl_->x.size()) - 1;
}

int PoseGraph::add_point(const Vec2& p, bool initialized) {
  impl_->x.push_back(p);
  impl_->pose_var.push_back(false);
  impl_->init.push_back(initialized);
  return static_cast<int>(impl_->x.size()) - 1;
}

void PoseGraph::add_prior_pose(int v, const Pose2& z, const Mat3& info) {
  impl_->add_factor({FType::PriorPose, FactorKind::Prior, {v}, z.vec(), info, 0.0});
}
void PoseGraph::add_prior_point(int v, const Vec2& z, const Mat2& info) {
  impl_->add_factor({FType::PriorPoint, FactorKind::Prior, {v}, z, info, 0.0});
}
void PoseGraph::add_between(int i, int j, const Pose2& z, const Mat3& info, FactorKind kind,
                            double huber) {
  impl_->add_factor({FType::Between, kind, {i, j}, z.vec(), info, huber});
}
void PoseGraph::add_between_calibrated(int i, int j, int calib, const Pose2& z, const Mat3& info,
                                       FactorKind kind) {
  impl_->add_factor({FType::BetweenCalib, kind, {i, j, calib}, z.vec(), info, 0.0});
}
void PoseGraph::add_point_obs(int pose, int point, const Vec2& z, const Mat2& info, FactorKind kind,
                              double huber) {
  impl_->add_factor({FType::PointObs, kind, {pose, point}, z, info, huber});
}
void PoseGraph::add_range(int a, int b, double dist, double sigma, FactorKind kind, double huber) {
  Eigen::VectorXd z(1);
  z << dist;
  Eigen::MatrixXd info(1, 1);
  info << 1.0 / (sigma * sigma);
  impl_->add_factor({FType::Range, kind, {a, b}, z, info, huber});
}

int PoseGraph::num_variables() const { return static_cast<int>(impl_->x.size()); }
bool PoseGraph::is_pose(int v) const { return impl_->pose_var[v]; }
bool PoseGraph::is_initialized(int v) const { return impl_->init[v]; }
int PoseGraph::dim(int v) const { return impl_->dim(v); }
Pose2 PoseGraph::pose(int v) const { return Impl::P(impl_->x[v]); }
Vec2 PoseGraph::point(int v) const { return impl_->x[v].head<2>(); }
Vec2 PoseGraph::position(int v) const { return impl_->x[v].head<2>(); }
void PoseGraph::set_pose(int v, const Pose2& p) {
  impl_->x[v] = p.vec();
  impl_->init[v] = true;
}
void PoseGraph::set_point(int v, const Vec2& p) {
  impl_->x[v] = p;
  impl_->init[v] = true;
}

bool PoseGraph::initialize() {
  Impl& I = *impl_;
  const int n = static_cast<int>(I.x.size());
  std::vector<std::vector<int>> adj(n);
  for (size_t f = 0; f < I.factors.size(); ++f) {
    for (int v : I.factors[f].vars) adj[v].push_back(static_cast<int>(f));
  }
  std::deque<int> q;
  for (const auto& f : I.factors) {
    if (f.type == FType::PriorPose && !I.init[f.vars[0]]) {
      I.x[f.vars[0]] = f.z;
      I.init[f.vars[0]] = true;
    } else if (f.type == FType::PriorPoint && !I.init[f.vars[0]]) {
      I.x[f.vars[0]] = f.z;
      I.init[f.vars[0]] = true;
    }
  }
  for (int v = 0; v < n; ++v) {
    if (I.init[v]) q.push_back(v);
  }
  while (!q.empty()) {
    const int v = q.front();
    q.pop_front();
    for (int fi : adj[v]) {
      const Factor& f = I.factors[fi];
      if (f.type == FType::Between || f.type == FType::BetweenCalib) {
        const int a = f.vars[0], b = f.vars[1];
        const Pose2 z = Impl::P(f.z);
        if (I.init[a] && !I.init[b]) {
          I.x[b] = Impl::P(I.x[a]).compose(z).vec();
          I.init[b] = true;
          q.push_back(b);
        } else if (I.init[b] && !I.init[a]) {
          I.x[a] = Impl::P(I.x[b]).compose(z.inverse()).vec();
          I.init[a] = true;
          q.push_back(a);
        }
      } else if (f.type == FType::PointObs) {
        const int a = f.vars[0], b = f.vars[1];
        if (I.init[a] && !I.init[b]) {
          I.x[b] = Impl::P(I.x[a]).transform(f.z.head<2>());
          I.init[b] = true;
          q.push_back(b);
        }
      }
    }
  }
  for (int v = 0; v < n; ++v) {
    if (!I.init[v]) return false;
  }
  return true;
}

SolveReport PoseGraph::optimize(int max_iterations) {
  Impl& I = *impl_;
  SolveReport rep;
  I.compute_offsets();
  if (I.total_dim == 0) {
    rep.converged = true;
    return rep;
  }
  double cost = I.cost(I.x);
  rep.initial_cost = cost;
  double lambda = 1e-4;
  Eigen::SparseMatrix<double> H;
  Eigen::VectorXd b;
  Eigen::SimplicialLDLT<Eigen::SparseMatrix<double>> solver;
  bool analyzed = false;
  int it = 0;
  for (; it < max_iterations; ++it) {
    I.build(&H, &b);
    if (!analyzed) {
      solver.analyzePattern(H);
      analyzed = true;
    }
    bool accepted = false;
    for (int tries = 0; tries < 10 && !accepted; ++tries) {
      Eigen::SparseMatrix<double> A = H;
      for (int k = 0; k < A.rows(); ++k) A.coeffRef(k, k) += lambda * H.coeff(k, k) + 1e-9;
      solver.factorize(A);
      if (solver.info() != Eigen::Success) {
        lambda *= 10;
        continue;
      }
      const Eigen::VectorXd dx = -solver.solve(b);
      auto xn = I.x;
      I.apply(&xn, dx);
      const double nc = I.cost(xn);
      if (nc <= cost) {
        const double rel = (cost - nc) / std::max(cost, 1e-300);
        I.x.swap(xn);
        cost = nc;
        lambda = std::max(lambda / 3.0, 1e-12);
        accepted = true;
        if (dx.lpNorm<Eigen::Infinity>() < 1e-9 || rel < 1e-12) {
          rep.converged = true;
        }
      } else {
        lambda *= 5.0;
      }
    }
    if (!accepted) {
      rep.converged = true;  // no descent direction left: at a minimum within tolerance
      rep.message = "LM step rejected; stopping at current estimate.";
      break;
    }
    if (rep.converged) break;
  }
  rep.iterations = it + 1;
  rep.final_cost = cost;
  int rdim = 0;
  for (const auto& f : I.factors) {
    std::vector<const Eigen::VectorXd*> ptr;
    for (int v : f.vars) ptr.push_back(&I.x[v]);
    const Eigen::VectorXd e = I.residual(f, ptr);
    const double s2 = e.dot(f.info * e);
    rep.chi2 += s2;
    rdim += static_cast<int>(e.size());
    auto& ks = rep.by_kind[f.kind];
    ks.count++;
    ks.chi2 += s2;
    ks.max_norm = std::max(ks.max_norm, std::sqrt(s2));
  }
  rep.dof = rdim - I.total_dim;
  return rep;
}

Eigen::MatrixXd PoseGraph::covariance(const std::vector<int>& vars) const {
  Impl& I = *impl_;
  I.compute_offsets();
  Eigen::SparseMatrix<double> H;
  Eigen::VectorXd b;
  I.build(&H, &b);
  Eigen::SimplicialLDLT<Eigen::SparseMatrix<double>> solver(H);
  int D = 0;
  for (int v : vars) D += I.dim(v);
  Eigen::MatrixXd out(D, D);
  if (solver.info() != Eigen::Success) {
    out.setConstant(std::numeric_limits<double>::infinity());
    return out;
  }
  int col = 0;
  for (int v : vars) {
    for (int d = 0; d < I.dim(v); ++d, ++col) {
      Eigen::VectorXd e = Eigen::VectorXd::Zero(I.total_dim);
      e(I.offset[v] + d) = 1.0;
      const Eigen::VectorXd x = solver.solve(e);
      int row = 0;
      for (int u : vars) {
        out.block(row, col, I.dim(u), 1) = x.segment(I.offset[u], I.dim(u));
        row += I.dim(u);
      }
    }
  }
  return 0.5 * (out + out.transpose());
}

}  // namespace mp
