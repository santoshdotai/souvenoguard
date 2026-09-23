// Accuracy definition (§0.2) and the confidence gatekeeper (§3.10).
//
//   Linear tolerance : max(rel * L, abs_m)      default max(1% of span, 2 cm)
//   Area tolerance   : area_rel * A             default 1% of area
//   Confidence       : P(|estimate - truth| <= tolerance) under the propagated
//                      Gaussian error model N(bias, (sigma * sigma_inflation)^2)
//   Final            : confidence >= required_confidence (default 0.99)
//
// The confidence is only as honest as the noise model feeding sigma. Until the
// noise model is calibrated against real ground truth (§8), treat it as a
// model prediction, not a guarantee. `sigma_inflation` is the safety factor.
#pragma once

namespace mp {

struct AccuracySpec {
  double rel = 0.01;
  double abs_m = 0.02;
  double area_rel = 0.01;
  double required_confidence = 0.99;
  double sigma_inflation = 1.0;
};

double linear_tolerance(double length_m, const AccuracySpec& spec);
double area_tolerance(double area_m2, const AccuracySpec& spec);

// P(|X| <= tol) for X ~ N(bias, sigma^2).
double confidence_within(double tol, double sigma, double bias = 0.0);

struct GateDecision {
  double tolerance = 0.0;
  double confidence = 0.0;
  bool is_final = false;
};

GateDecision gate_linear(double length_m, double sigma_m, double bias_m, const AccuracySpec& spec);
GateDecision gate_area(double area_m2, double sigma_m2, double bias_m2, const AccuracySpec& spec);

}  // namespace mp
