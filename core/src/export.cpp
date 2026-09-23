#include "measurepro/export.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <sstream>

namespace mp {

namespace {

std::string num(double v, int prec = 4) {
  if (!std::isfinite(v)) return "null";
  char buf[64];
  std::snprintf(buf, sizeof(buf), "%.*f", prec, v);
  return buf;
}

std::string jstr(const std::string& s) {
  std::string o = "\"";
  for (char c : s) {
    switch (c) {
      case '"': o += "\\\""; break;
      case '\\': o += "\\\\"; break;
      case '\n': o += "\\n"; break;
      case '\t': o += "\\t"; break;
      default:
        if (static_cast<unsigned char>(c) < 0x20) {
          char b[8];
          std::snprintf(b, sizeof(b), "\\u%04x", c);
          o += b;
        } else {
          o += c;
        }
    }
  }
  return o + "\"";
}

std::string jbool(bool b) { return b ? "true" : "false"; }

std::string jpt(const Vec2& p) { return "[" + num(p.x()) + "," + num(p.y()) + "]"; }

const char* opening_name(Opening::Type t) {
  switch (t) {
    case Opening::Type::Door: return "door";
    case Opening::Type::Window: return "window";
    case Opening::Type::Occluded: return "occluded";
  }
  return "unknown";
}

std::string xml(const std::string& s) {
  std::string o;
  for (char c : s) {
    if (c == '<') o += "&lt;";
    else if (c == '>') o += "&gt;";
    else if (c == '&') o += "&amp;";
    else if (c == '"') o += "&quot;";
    else o += c;
  }
  return o;
}

}  // namespace

std::string format_length(double m, Units u) {
  if (u == Units::Metric) return num(m, 2) + " m";
  const double total_in = std::round(m * 39.37007874015748 * 8.0) / 8.0;
  int ft = static_cast<int>(std::floor(total_in / 12.0));
  double inch = total_in - 12.0 * ft;
  int whole = static_cast<int>(std::floor(inch));
  int eighths = static_cast<int>(std::round((inch - whole) * 8));
  if (eighths == 8) {
    ++whole;
    eighths = 0;
  }
  if (whole == 12) {
    ++ft;
    whole = 0;
  }
  std::string s = std::to_string(ft) + "' " + std::to_string(whole);
  if (eighths) {
    int n = eighths, d = 8;
    while (n % 2 == 0) {
      n /= 2;
      d /= 2;
    }
    s += " " + std::to_string(n) + "/" + std::to_string(d);
  }
  return s + "\"";
}

std::string format_area(double m2, Units u) {
  const std::string a = num(m2, 2) + " m\xC2\xB2";
  const std::string b = num(m2 * kSqftPerM2, 1) + " sq ft";
  return u == Units::Metric ? a + " (" + b + ")" : b + " (" + a + ")";
}

std::string to_json(const FloorPlan& p, const std::string& project) {
  std::ostringstream o;
  o << "{\n  \"schema\": \"measurepro.floorplan/1\",\n";
  o << "  \"project\": " << jstr(project) << ",\n";
  o << "  \"ok\": " << jbool(p.ok) << ",\n";
  if (!p.ok) {
    o << "  \"error\": " << jstr(p.error) << "\n}\n";
    return o.str();
  }
  o << "  \"status\": " << jstr(p.all_final ? "final" : "needs_rescan") << ",\n";
  o << "  \"units\": \"m\",\n";
  o << "  \"accuracy_definition\": \"linear: max(1% of span, 2 cm); area: 1%; final iff confidence >= 0.99\",\n";
  o << "  \"scale\": {\"factor\": " << num(p.scale, 6) << ", \"sigma\": " << num(p.scale_sigma, 6) << "},\n";
  o << "  \"area\": {\"m2\": " << num(p.area, 3) << ", \"sqft\": " << num(p.area * kSqftPerM2, 2)
    << ", \"sigma_m2\": " << num(p.area_sigma, 4) << ", \"confidence\": " << num(p.area_gate.confidence, 4)
    << ", \"final\": " << jbool(p.area_gate.is_final) << "},\n";
  if (p.has_ceiling) {
    o << "  \"ceiling_height\": {\"m\": " << num(p.ceiling_height) << ", \"sigma_m\": "
      << num(p.ceiling_sigma) << ", \"confidence\": " << num(p.ceiling_gate.confidence)
      << ", \"final\": " << jbool(p.ceiling_gate.is_final) << "},\n";
  } else {
    o << "  \"ceiling_height\": null,\n";
  }
  o << "  \"walls\": [\n";
  for (size_t i = 0; i < p.walls.size(); ++i) {
    const auto& w = p.walls[i];
    o << "    {\"id\": " << w.id << ", \"start\": " << jpt(w.start) << ", \"end\": " << jpt(w.end)
      << ", \"length_m\": " << num(w.length) << ", \"sigma_m\": " << num(w.sigma)
      << ", \"confidence\": " << num(w.gate.confidence) << ", \"final\": " << jbool(w.gate.is_final)
      << ", \"coverage\": " << num(w.coverage, 3) << ", \"manhattan_snapped\": " << jbool(w.snapped)
      << ", \"corner_unobserved\": " << jbool(w.corner_unobserved) << ", \"openings\": [";
    for (size_t k = 0; k < w.openings.size(); ++k) {
      const auto& op = w.openings[k];
      o << (k ? ", " : "") << "{\"type\": " << jstr(opening_name(op.type)) << ", \"offset_m\": "
        << num(op.u0, 3) << ", \"width_m\": " << num(op.width(), 3) << ", \"bottom_m\": "
        << num(op.bottom, 3) << ", \"top_m\": " << num(op.top, 3) << "}";
    }
    o << "]}" << (i + 1 < p.walls.size() ? "," : "") << "\n";
  }
  o << "  ],\n  \"obstacles\": [";
  for (size_t i = 0; i < p.obstacles.size(); ++i) {
    o << (i ? ", " : "") << "[";
    for (size_t k = 0; k < p.obstacles[i].size(); ++k) o << (k ? ", " : "") << jpt(p.obstacles[i][k]);
    o << "]";
  }
  o << "],\n  \"warnings\": [";
  for (size_t i = 0; i < p.warnings.size(); ++i) o << (i ? ", " : "") << jstr(p.warnings[i]);
  o << "],\n";

  // CamPlan-style block: flat walls / openings / ceiling / obstacles.
  o << "  \"camplan\": {\n    \"version\": 1,\n";
  o << "    \"ceiling_height_m\": " << (p.has_ceiling ? num(p.ceiling_height) : "null") << ",\n";
  o << "    \"walls\": [";
  for (size_t i = 0; i < p.walls.size(); ++i) {
    const auto& w = p.walls[i];
    o << (i ? ", " : "") << "{\"id\": " << w.id << ", \"x1\": " << num(w.start.x()) << ", \"y1\": "
      << num(w.start.y()) << ", \"x2\": " << num(w.end.x()) << ", \"y2\": " << num(w.end.y())
      << ", \"length_m\": " << num(w.length) << "}";
  }
  o << "],\n    \"openings\": [";
  bool first = true;
  for (const auto& w : p.walls) {
    for (const auto& op : w.openings) {
      if (op.type == Opening::Type::Occluded) continue;
      o << (first ? "" : ", ") << "{\"wall_id\": " << w.id << ", \"type\": " << jstr(opening_name(op.type))
        << ", \"offset_m\": " << num(op.u0, 3) << ", \"width_m\": " << num(op.width(), 3)
        << ", \"sill_m\": " << num(op.bottom, 3) << ", \"height_m\": " << num(op.top - op.bottom, 3) << "}";
      first = false;
    }
  }
  o << "],\n    \"obstacles\": [";
  for (size_t i = 0; i < p.obstacles.size(); ++i) {
    o << (i ? ", " : "") << "{\"polygon\": [";
    for (size_t k = 0; k < p.obstacles[i].size(); ++k) o << (k ? ", " : "") << jpt(p.obstacles[i][k]);
    o << "]}";
  }
  o << "]\n  }\n}\n";
  return o.str();
}

std::string to_json(const MergeResult& m, const std::string& project) {
  std::ostringstream o;
  o << "{\n  \"schema\": \"measurepro.floormerge/1\",\n  \"project\": " << jstr(project) << ",\n";
  o << "  \"ok\": " << jbool(m.ok) << ",\n";
  if (!m.ok) {
    o << "  \"error\": " << jstr(m.error) << "\n}\n";
    return o.str();
  }
  o << "  \"status\": " << jstr(m.all_final ? "final" : "needs_rescan") << ",\n";
  o << "  \"area\": {\"m2\": " << num(m.area, 2) << ", \"sqft\": " << num(m.area * kSqftPerM2, 1)
    << ", \"sigma_m2\": " << num(m.area_sigma, 3) << ", \"confidence\": " << num(m.area_gate.confidence)
    << ", \"final\": " << jbool(m.area_gate.is_final) << "},\n";
  o << "  \"residuals\": {\"chi2_per_dof\": " << num(m.chi2_per_dof) << ", \"consistent\": "
    << jbool(m.consistent) << "},\n";
  o << "  \"walls\": [\n";
  for (size_t i = 0; i < m.walls.size(); ++i) {
    const auto& w = m.walls[i];
    o << "    {\"from\": " << w.from_corner << ", \"to\": " << w.to_corner << ", \"start\": " << jpt(w.a)
      << ", \"end\": " << jpt(w.b) << ", \"length_m\": " << num(w.length) << ", \"sigma_m\": "
      << num(w.sigma) << ", \"confidence\": " << num(w.gate.confidence) << ", \"final\": "
      << jbool(w.gate.is_final) << "}" << (i + 1 < m.walls.size() ? "," : "") << "\n";
  }
  o << "  ],\n  \"anchors\": [";
  bool first = true;
  for (const auto& [id, p] : m.markers) {
    const auto& c = m.marker_cov.at(id);
    o << (first ? "" : ", ") << "{\"id\": " << id << ", \"pose\": [" << num(p.x) << "," << num(p.y) << ","
      << num(p.theta) << "], \"sigma_xy_m\": " << num(std::sqrt(std::max(0.0, c(0, 0) + c(1, 1)))) << "}";
    first = false;
  }
  o << "],\n  \"zone_drift\": [";
  for (size_t i = 0; i < m.drift.size(); ++i) {
    const auto& d = m.drift[i];
    o << (i ? ", " : "") << "{\"zone\": " << d.zone_id << ", \"path_m\": " << num(d.path_length, 1)
      << ", \"closure_gap_m\": " << num(d.closure_gap_m, 3) << ", \"closure_gap_pct\": "
      << num(d.closure_gap_pct, 3) << "}";
  }
  o << "],\n  \"warnings\": [";
  for (size_t i = 0; i < m.warnings.size(); ++i) o << (i ? ", " : "") << jstr(m.warnings[i]);
  o << "]\n}\n";
  return o.str();
}

std::string to_svg(const FloorPlan& p, Units units) {
  std::ostringstream o;
  if (!p.ok || p.polygon.empty()) {
    o << "<svg xmlns=\"http://www.w3.org/2000/svg\" width=\"400\" height=\"60\"><text x=\"10\" y=\"35\">"
      << xml(p.error) << "</text></svg>\n";
    return o.str();
  }
  Vec2 lo = p.polygon[0], hi = p.polygon[0];
  for (const auto& v : p.polygon) {
    lo = lo.cwiseMin(v);
    hi = hi.cwiseMax(v);
  }
  const double margin = 60, W = 900;
  const double span = std::max((hi - lo).maxCoeff(), 1e-3);
  const double s = (W - 2 * margin) / span;
  const double Hpx = (hi.y() - lo.y()) * s + 2 * margin + 40;
  auto X = [&](const Vec2& v) { return margin + (v.x() - lo.x()) * s; };
  auto Y = [&](const Vec2& v) { return Hpx - 40 - margin - (v.y() - lo.y()) * s; };
  o << "<svg xmlns=\"http://www.w3.org/2000/svg\" width=\"" << num(W, 0) << "\" height=\"" << num(Hpx, 0)
    << "\" font-family=\"sans-serif\" font-size=\"13\">\n";
  o << "<rect width=\"100%\" height=\"100%\" fill=\"white\"/>\n";
  o << "<polygon points=\"";
  for (const auto& v : p.polygon) o << num(X(v), 1) << "," << num(Y(v), 1) << " ";
  o << "\" fill=\"#f4f6f8\" stroke=\"none\"/>\n";
  for (const auto& w : p.walls) {
    const char* col = w.gate.is_final ? "#1b7f3b" : "#c62828";
    o << "<line x1=\"" << num(X(w.start), 1) << "\" y1=\"" << num(Y(w.start), 1) << "\" x2=\""
      << num(X(w.end), 1) << "\" y2=\"" << num(Y(w.end), 1) << "\" stroke=\"" << col
      << "\" stroke-width=\"4\"/>\n";
    const Vec2 d = (w.end - w.start).normalized();
    for (const auto& op : w.openings) {
      if (op.type == Opening::Type::Occluded) continue;
      const Vec2 a = w.start + d * op.u0, b = w.start + d * op.u1;
      o << "<line x1=\"" << num(X(a), 1) << "\" y1=\"" << num(Y(a), 1) << "\" x2=\"" << num(X(b), 1)
        << "\" y2=\"" << num(Y(b), 1) << "\" stroke=\""
        << (op.type == Opening::Type::Door ? "#8d6e63" : "#4fc3f7") << "\" stroke-width=\"6\"/>\n";
    }
    // Label inside the room (CCW polygon: interior on the left).
    const Vec2 mid = 0.5 * (w.start + w.end);
    const Vec2 inward(-d.y(), d.x());
    const Vec2 lp = mid + inward * (18.0 / s);
    std::string label = format_length(w.length, units) + " \xC2\xB1" + num(w.sigma * 100, 1) + " cm";
    if (!w.gate.is_final) label += " RESCAN";
    o << "<text x=\"" << num(X(lp), 1) << "\" y=\"" << num(Y(lp), 1) << "\" text-anchor=\"middle\" fill=\""
      << col << "\">" << xml(label) << "</text>\n";
  }
  for (const auto& ob : p.obstacles) {
    o << "<polygon points=\"";
    for (const auto& v : ob) o << num(X(v), 1) << "," << num(Y(v), 1) << " ";
    o << "\" fill=\"#9e9e9e\"/>\n";
  }
  o << "<text x=\"" << num(margin, 0) << "\" y=\"" << num(Hpx - 20, 0) << "\">Area "
    << xml(format_area(p.area, units)) << " \xC2\xB1" << num(p.area_sigma, 2) << " m\xC2\xB2";
  if (p.has_ceiling) o << " \xC2\xB7 Ceiling " << xml(format_length(p.ceiling_height, units));
  o << (p.all_final ? " \xC2\xB7 FINAL" : " \xC2\xB7 NOT FINAL - rescan red walls") << "</text>\n";
  o << "</svg>\n";
  return o.str();
}

std::string to_dxf(const FloorPlan& p) {
  std::ostringstream o;
  auto line = [&](const char* layer, const Vec2& a, const Vec2& b) {
    o << "0\nLINE\n8\n" << layer << "\n10\n" << num(a.x()) << "\n20\n" << num(a.y()) << "\n30\n0.0\n11\n"
      << num(b.x()) << "\n21\n" << num(b.y()) << "\n31\n0.0\n";
  };
  auto text = [&](const char* layer, const Vec2& at, double h, const std::string& t) {
    o << "0\nTEXT\n8\n" << layer << "\n10\n" << num(at.x()) << "\n20\n" << num(at.y()) << "\n30\n0.0\n40\n"
      << num(h, 3) << "\n1\n" << t << "\n";
  };
  o << "0\nSECTION\n2\nHEADER\n9\n$INSUNITS\n70\n6\n0\nENDSEC\n";  // 6 = metres
  o << "0\nSECTION\n2\nENTITIES\n";
  if (p.ok) {
    for (const auto& w : p.walls) {
      line("WALLS", w.start, w.end);
      const Vec2 d = (w.end - w.start).normalized();
      for (const auto& op : w.openings) {
        if (op.type == Opening::Type::Occluded) continue;
        line("OPENINGS", w.start + d * op.u0, w.start + d * op.u1);
      }
      const Vec2 mid = 0.5 * (w.start + w.end) + Vec2(-d.y(), d.x()) * 0.15;
      text("DIMENSIONS", mid, 0.1, num(w.length, 3) + (w.gate.is_final ? "" : " RESCAN"));
    }
    for (const auto& ob : p.obstacles) {
      for (size_t k = 0; k < ob.size(); ++k) line("OBSTACLES", ob[k], ob[(k + 1) % ob.size()]);
    }
  }
  o << "0\nENDSEC\n0\nEOF\n";
  return o.str();
}

}  // namespace mp
