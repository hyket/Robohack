#pragma once

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

namespace robohack_t5
{

struct Point
{
  double x;
  double y;
};

// Soft clearance metric for the convex, padded footprint used on the Go1.
// Each occupied cell is represented by its center and circumscribed radius.
class FootprintClearance
{
public:
  void setFootprint(const std::vector<Point> & polygon, double resolution)
  {
    faces_.clear();
    radius_ = 0.0;
    cell_radius_ = resolution / std::sqrt(2.0);
    if (polygon.size() < 3) {
      return;
    }

    double area = 0.0;
    for (std::size_t i = 0; i < polygon.size(); ++i) {
      const auto & a = polygon[i];
      const auto & b = polygon[(i + 1) % polygon.size()];
      area += a.x * b.y - a.y * b.x;
    }
    const double winding = std::copysign(1.0, area);
    for (std::size_t i = 0; i < polygon.size(); ++i) {
      const auto & a = polygon[i];
      const auto & b = polygon[(i + 1) % polygon.size()];
      radius_ = std::max(radius_, std::hypot(a.x, a.y));
      const double length = std::hypot(b.x - a.x, b.y - a.y);
      if (length > 1e-6) {
        const double nx = winding * (b.y - a.y) / length;
        const double ny = winding * (a.x - b.x) / length;
        faces_.push_back({nx, ny, nx * a.x + ny * a.y});
      }
    }
  }

  double shortfall(const Point & center, double yaw, double margin) const
  {
    if (faces_.empty()) {
      return 0.0;
    }
    const double cos_yaw = std::cos(yaw);
    const double sin_yaw = std::sin(yaw);
    double nearest = margin + cell_radius_;
    const double search_radius = radius_ + nearest;
    for (const auto & obstacle : obstacles) {
      const double dx = obstacle.x - center.x;
      const double dy = obstacle.y - center.y;
      if (dx * dx + dy * dy > search_radius * search_radius) {
        continue;
      }
      const double x = cos_yaw * dx + sin_yaw * dy;
      const double y = -sin_yaw * dx + cos_yaw * dy;
      // Outside a convex polygon, its most separating face gives a lower
      // bound on distance. Inside, it gives signed depth to the nearest face.
      double separation = -std::numeric_limits<double>::infinity();
      for (const auto & face : faces_) {
        separation = std::max(separation, face.nx * x + face.ny * y - face.offset);
        if (separation >= nearest) {
          break;
        }
      }
      nearest = std::min(nearest, separation);
    }
    return margin + cell_radius_ - nearest;
  }

  std::vector<Point> obstacles;

private:
  struct Face
  {
    double nx;
    double ny;
    double offset;
  };
  std::vector<Face> faces_;
  double cell_radius_ = 0.0;
  double radius_ = 0.0;
};

// Compare all candidate endpoints on the same upcoming cross-section. A
// trajectory cannot improve this preview by stopping before the obstruction.
struct PathCrossSection
{
  Point center;
  Point tangent;

  Point project(const Point & endpoint) const
  {
    const double along = (center.x - endpoint.x) * tangent.x +
      (center.y - endpoint.y) * tangent.y;
    return {endpoint.x + along * tangent.x, endpoint.y + along * tangent.y};
  }
};

inline double trajectoryShortfall(
  const FootprintClearance & map, const Point & mid, double mid_yaw, const Point & end,
  double end_yaw, const std::vector<PathCrossSection> & previews, double margin)
{
  double worst = 0.35 * map.shortfall(mid, mid_yaw, margin) +
    0.65 * map.shortfall(end, end_yaw, margin);
  for (const auto & section : previews) {
    worst = std::max(worst, map.shortfall(section.project(end), end_yaw, margin));
  }
  // A narrowing already visible in preview must not be charged a second time
  // as the body enters it. Equal lane and yaw then leave forward progress free.
  return worst;
}

}  // namespace robohack_t5
