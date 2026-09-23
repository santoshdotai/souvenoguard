// Plan exports (§1): JSON (MeasurePro schema + CamPlan-style block), SVG, DXF.
// PDF is produced by the platform layer from the SVG.
#pragma once

#include <string>

#include "measurepro/floor_merge.hpp"
#include "measurepro/floorplan.hpp"

namespace mp {

enum class Units { Metric, Imperial };

std::string format_length(double m, Units u);  // "3.42 m" or "11' 2 5/8\""
std::string format_area(double m2, Units u);   // always shows both units

// Walls, openings, ceiling height, obstacles, per-value sigma/confidence/final.
std::string to_json(const FloorPlan& plan, const std::string& project_name);
std::string to_json(const MergeResult& merge, const std::string& project_name);

// Dimensioned plan. Non-final walls are drawn red and labelled "RESCAN".
std::string to_svg(const FloorPlan& plan, Units units);

// AutoCAD R12 ASCII DXF: layers WALLS, OPENINGS, OBSTACLES, DIMENSIONS.
std::string to_dxf(const FloorPlan& plan);

}  // namespace mp
