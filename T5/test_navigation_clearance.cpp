// Build from the repository root with c++ -std=c++17 T5/test_navigation_clearance.cpp.
#include <algorithm>
#include <cassert>
#include <cmath>
#include <vector>

#include "path_progress_critic/footprint_clearance.hpp"

using robohack_t5::FootprintClearance;
using robohack_t5::PathCrossSection;
using robohack_t5::Point;

int main()
{
  // Asymmetric passage with an opening 0.65 m wide between a wall and a baffle.
  const double resolution = 0.025;
  const double margin = 0.10;
  const double lane_y = -0.175;
  std::vector<Point> footprint{{0.31, 0.25}, {-0.46, 0.25}, {-0.46, -0.25}, {0.31, -0.25}};
  FootprintClearance map;
  map.setFootprint(footprint, resolution);
  assert(map.shortfall({0.0, 0.0}, 0.0, margin) == 0.0);
  // The same obstacle overlaps the hind-knee envelope only when the robot faces away from it.
  map.obstacles.push_back({-0.44, 0.0});
  assert(map.shortfall({0.0, 0.0}, 0.0, margin) > margin);
  assert(map.shortfall({0.0, 0.0}, std::acos(-1.0), margin) == 0.0);
  map.obstacles.clear();
  for (int i = -40; i <= 80; ++i) {
    map.obstacles.push_back({i * resolution, -0.50});
    map.obstacles.push_back({i * resolution, 0.50});
  }
  for (int x = 32; x <= 38; ++x) {
    for (int y = 6; y <= 20; ++y) {
      map.obstacles.push_back({x * resolution, y * resolution});
    }
  }
  const auto deficit = [&](Point center, double yaw) {
      return map.shortfall(center, yaw, margin);
    };
  const auto centered = deficit({0.85, lane_y}, 0.0);
  assert(centered > 0.0 && centered < margin);  // Actual free clearance at this pose.
  assert(deficit({0.85, lane_y + 0.06}, 0.0) > margin);
  assert(deficit({0.85, lane_y - 0.06}, 0.0) > margin);
  assert(deficit({0.85, lane_y}, 0.25) > margin);

  // Both approaches can still execute the hard-checked local DWB segment.
  // The straight but off-center body is already headed toward the baffle.
  const Point off_center{0.25, -0.035};
  const Point aligned{0.25, lane_y};
  const PathCrossSection entry{{0.65, lane_y}, {1.0, 0.0}};
  assert(deficit(off_center, 0.0) < deficit(aligned, 0.0));
  assert(robohack_t5::trajectoryShortfall(map, off_center, 0.0, off_center, 0.0, {entry}, margin) >
    robohack_t5::trajectoryShortfall(map, aligned, 0.0, aligned, 0.0, {entry}, margin));
  assert(deficit(entry.project({0.0, lane_y}), 0.0) == deficit(entry.project(aligned), 0.0));
  std::reverse(footprint.begin(), footprint.end());
  map.setFootprint(footprint, resolution);
  assert(std::abs(centered - deficit({0.85, lane_y}, 0.0)) < 1e-10);

  const double yaw = 0.72;
  auto rotate = [yaw](Point point) {
      return Point{std::cos(yaw) * point.x - std::sin(yaw) * point.y,
        std::sin(yaw) * point.x + std::cos(yaw) * point.y};
    };
  for (auto & obstacle : map.obstacles) {
    obstacle = rotate(obstacle);
  }
  const PathCrossSection rotated{rotate(entry.center), rotate(entry.tangent)};
  const auto probe = rotated.project(rotate(aligned));
  const auto expected = rotate(entry.project(aligned));
  assert(std::hypot(probe.x - expected.x, probe.y - expected.y) < 1e-10);
  assert(std::abs(centered - deficit(rotate({0.85, lane_y}), yaw)) < 1e-10);

  // Both walls of a 0.62 m opening start at the same longitudinal station.
  // A centered robot has less realized clearance as it enters. Once previewed,
  // this must not create a virtual wall that makes the tracker stop short.
  map.obstacles.clear();
  for (int i = 0; i <= 50; ++i) {
    for (double y : {-0.31, 0.31}) {
      map.obstacles.push_back({0.08 + i * resolution, y});
    }
  }
  const double start_x = -0.390;
  const std::vector<PathCrossSection> opening{
    {{start_x + 0.40, 0.0}, {1.0, 0.0}}, {{start_x + 0.65, 0.0}, {1.0, 0.0}}};
  auto shortfall = [&](double end_x) {
      return robohack_t5::trajectoryShortfall(map, {(start_x + end_x) / 2, 0.0}, 0.0,
        {end_x, 0.0}, 0.0, opening, margin);
    };
  const double slow = -0.355;
  const double fast = -0.290;
  assert(deficit({fast, 0.0}, 0.0) > deficit({slow, 0.0}, 0.0));
  assert(std::abs(shortfall(slow) - shortfall(fast)) < 1e-10);
  auto progress_score = [&](double x) {return 40.0 * (0.35 - (x - start_x) + 3.0 * shortfall(x));};
  assert(progress_score(fast) < progress_score(slow));
  assert(progress_score(fast) < progress_score(start_x));
}
