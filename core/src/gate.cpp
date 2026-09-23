#include "measurepro/gate.hpp"

#include <algorithm>
#include <cmath>

#include "measurepro/types.hpp"

namespace mp {

double wrap_angle(double a) {
  a = std::fmod(a + kPi, 2.0 * kPi);
  if (a <= 0) a += 2.0 * kPi;
  return a - kPi;
}

double polygon_signed_area(const std::vector<Vec2>& poly) {
  const size_t n = poly.size();
  if (n < 3) return 0.0;
  double s = 0.0;
  for (size_t i = 0; i < n; ++i) {
    const Vec2& a = poly[i];
    const Vec2& b = poly[(i + 1) % n];
    s += a.x() * b.y() - b.x() * a.y();
  }
  return 0.5 * s;
}

double polygon_area(const std::vector<Vec2>& poly) { return std::abs(polygon_signed_area(poly)); }

bool point_in_polygon(const Vec2& p, const std::vector<Vec2>& poly) {
  bool inside = false;
  const size_t n = poly.size();
  for (size_t i = 0, j = n - 1; i < n; j = i++) {
    const Vec2& a = poly[i];
    const Vec2& b = poly[j];
    if (((a.y() > p.y()) != (b.y() > p.y())) &&
        (p.x() < (b.x() - a.x()) * (p.y() - a.y()) / (b.y() - a.y()) + a.x())) {
      inside = !inside;
    }
  }
  return inside;
}

double linear_tolerance(double length_m, const AccuracySpec& spec) {
  return std::max(spec.rel * std::abs(length_m), spec.abs_m);
}

double area_tolerance(double area_m2, const AccuracySpec& spec) {
  return spec.area_rel * std::abs(area_m2);
}

double confidence_within(double tol, double sigma, double bias) {
  if (!(sigma > 0.0)) return std::abs(bias) <= tol ? 1.0 : 0.0;
  const double s = sigma * std::sqrt(2.0);
  return 0.5 * (std::erf((tol - bias) / s) + std::erf((tol + bias) / s));
}

static GateDecision decide(double tol, double sigma, double bias, const AccuracySpec& spec) {
  GateDecision g;
  g.tolerance = tol;
  g.confidence = confidence_within(tol, sigma * spec.sigma_inflation, bias);
  g.is_final = std::isfinite(sigma) && g.confidence >= spec.required_confidence;
  return g;
}

GateDecision gate_linear(double length_m, double sigma_m, double bias_m, const AccuracySpec& spec) {
  return decide(linear_tolerance(length_m, spec), sigma_m, bias_m, spec);
}

GateDecision gate_area(double area_m2, double sigma_m2, double bias_m2, const AccuracySpec& spec) {
  return decide(area_tolerance(area_m2, spec), sigma_m2, bias_m2, spec);
}

}  // namespace mp
