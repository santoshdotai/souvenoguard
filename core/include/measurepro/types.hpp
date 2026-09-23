// Core value types shared by every module.
//
// Coordinate convention (all modules): metres, right-handed, Z UP and
// gravity-aligned. The platform layer converts from ARKit (Y-up) / ARCore
// (Y-up) before handing data to the core. Gravity is observable from the IMU,
// so roll/pitch are not estimated here; floor-plan graphs are 2D (x, y, yaw).
#pragma once

#include <Eigen/Core>
#include <cstdint>
#include <vector>

namespace mp {

using Vec2 = Eigen::Vector2d;
using Vec3 = Eigen::Vector3d;
using Mat2 = Eigen::Matrix2d;
using Mat3 = Eigen::Matrix3d;

constexpr double kPi = 3.14159265358979323846;
constexpr double kSqftPerM2 = 10.763910416709722;
constexpr double kFtPerM = 3.280839895013123;

inline double deg2rad(double d) { return d * kPi / 180.0; }
inline double rad2deg(double r) { return r * 180.0 / kPi; }

// Wrap angle to (-pi, pi].
double wrap_angle(double a);

// Semantic label produced by the on-device segmentation model (§3.6).
enum class Label : int8_t {
  Unknown = -1,
  Wall = 0,
  Floor = 1,
  Ceiling = 2,
  Door = 3,
  Window = 4,
  Clutter = 5,
};

struct PointCloud {
  std::vector<Vec3> points;
  // Either empty (no segmentation available) or the same size as `points`.
  std::vector<Label> labels;

  bool has_labels() const { return !labels.empty() && labels.size() == points.size(); }
  size_t size() const { return points.size(); }
};

// Signed polygon area (positive for counter-clockwise vertex order).
double polygon_signed_area(const std::vector<Vec2>& poly);
double polygon_area(const std::vector<Vec2>& poly);
bool point_in_polygon(const Vec2& p, const std::vector<Vec2>& poly);

}  // namespace mp
