#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>

// Match T4's scan geometry, preserving the widest valid span for each beam.
extern "C" void go1_surface_normals(
  const double * points, const std::int64_t * indices, std::size_t count, double * normals)
{
  std::fill_n(normals, 2 * count, 0.0);
  for (const std::size_t half_width : {1, 2, 4, 8, 16}) {
    const std::size_t width = 2 * half_width;
    if (count <= width) {
      break;
    }
    for (std::size_t left = 0; left + width < count; ++left) {
      const std::size_t right = left + width;
      if (indices[right] - indices[left] != static_cast<std::int64_t>(width)) {
        continue;
      }
      const double x = points[2 * left];
      const double y = points[2 * left + 1];
      const double dx = points[2 * right] - x;
      const double dy = points[2 * right + 1] - y;
      const double span = std::sqrt(dx * dx + dy * dy);
      if (!(span > 0.075 && span < 0.9)) {
        continue;
      }
      const double nx = -dy / span;
      const double ny = dx / span;
      const auto distance_to_chord = [&](std::size_t beam) {
        return std::abs((points[2 * beam] - x) * nx + (points[2 * beam + 1] - y) * ny);
      };
      const std::size_t center = left + half_width;
      if (!(distance_to_chord(center) < 0.025)) {
        continue;
      }
      if (half_width > 1 &&
        !(distance_to_chord(left + half_width / 2) < 0.035 &&
        distance_to_chord(left + 3 * half_width / 2) < 0.035))
      {
        continue;
      }
      normals[2 * center] = nx;
      normals[2 * center + 1] = ny;
    }
  }
}
