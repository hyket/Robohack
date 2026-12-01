// Build from the repository root with c++ -std=c++17 T5/test_navigation_clearance.cpp.
#include <cassert>
#include <cmath>
#include <vector>

#include "path_progress_critic/footprint_clearance.hpp"

using robohack_t5::FootprintClearance;
using robohack_t5::PathCrossSection;
using robohack_t5::Point;
using robohack_t5::trajectoryShortfall;

namespace
{

constexpr double resolution = 0.025;
constexpr double margin = 0.10;
const std::vector<Point> footprint{{0.31, 0.25}, {-0.46, 0.25}, {-0.46, -0.25}, {0.31, -0.25}};

void checkOccupiedCellsAcrossFootprint()
{
  using robohack_t5::overlapsCell;
  assert(overlapsCell(footprint, {-0.20, 0.0}, resolution / 2));
  assert(overlapsCell(footprint, {0.0, 0.257}, resolution / 2));
  for (int step = 0; step < 60; ++step) {
    const double x = step * resolution;
    assert(!overlapsCell(footprint, {x, -0.31}, resolution / 2));
    assert(!overlapsCell(footprint, {x, 0.31}, resolution / 2));
  }
}

void checkHindKneeClearance()
{
  FootprintClearance map;
  map.setFootprint(footprint, resolution);
  assert(map.shortfall({0.0, 0.0}, 0.0, margin) == 0.0);
  // The rear envelope extends farther from the trunk than the front.
  map.obstacles.push_back({-0.44, 0.0});
  assert(map.shortfall({0.0, 0.0}, 0.0, margin) > margin);
  assert(map.shortfall({0.0, 0.0}, std::acos(-1.0), margin) == 0.0);
}

void checkNarrowingPreview()
{
  // Asymmetric passage with a 0.65 m opening between a wall and a baffle.
  constexpr double lane_y = -0.175;
  FootprintClearance map;
  map.setFootprint(footprint, resolution);
  for (int i = -40; i <= 80; ++i) {
    map.obstacles.push_back({i * resolution, -0.50});
    map.obstacles.push_back({i * resolution, 0.50});
  }
  for (int x = 32; x <= 38; ++x) {
    for (int y = 6; y <= 20; ++y) {
      map.obstacles.push_back({x * resolution, y * resolution});
    }
  }
  const Point center_in_opening{0.85, lane_y};
  const double centered = map.shortfall(center_in_opening, 0.0, margin);
  assert(centered > 0.0 && centered < margin);
  assert(map.shortfall({0.85, lane_y + 0.06}, 0.0, margin) > margin);
  assert(map.shortfall({0.85, lane_y - 0.06}, 0.0, margin) > margin);
  assert(map.shortfall(center_in_opening, 0.25, margin) > margin);

  // Both approaches can still execute the hard-checked local DWB segment.
  // The straight but off-center body is already headed toward the baffle.
  const Point off_center{0.25, -0.035};
  const Point aligned{0.25, lane_y};
  const std::vector<PathCrossSection> previews{{{0.65, lane_y}, {1.0, 0.0}}};
  const auto & entry = previews.front();
  assert(map.shortfall(off_center, 0.0, margin) < map.shortfall(aligned, 0.0, margin));
  assert(trajectoryShortfall(map, off_center, 0.0, off_center, 0.0, previews, margin) >
    trajectoryShortfall(map, aligned, 0.0, aligned, 0.0, previews, margin));
  const std::vector<Point> clockwise(footprint.rbegin(), footprint.rend());
  map.setFootprint(clockwise, resolution);
  assert(std::abs(centered - map.shortfall(center_in_opening, 0.0, margin)) < 1e-10);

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
  assert(std::abs(centered - map.shortfall(rotate(center_in_opening), yaw, margin)) < 1e-10);
}

void checkProgressIntoOpening()
{
  // The preview accounts for the narrowing before the robot reaches it.
  FootprintClearance map;
  map.setFootprint(footprint, resolution);
  for (int i = 0; i <= 50; ++i) {
    for (double y : {-0.31, 0.31}) {
      map.obstacles.push_back({0.08 + i * resolution, y});
    }
  }
  const double start_x = -0.39;
  const std::vector<PathCrossSection> opening{
    {{start_x + 0.40, 0.0}, {1.0, 0.0}}, {{start_x + 0.65, 0.0}, {1.0, 0.0}}};
  auto shortfall = [&](double end_x) {
      return trajectoryShortfall(map, {(start_x + end_x) / 2, 0.0}, 0.0,
        {end_x, 0.0}, 0.0, opening, margin);
    };
  const double slow = -0.355;
  const double fast = -0.290;
  assert(map.shortfall({fast, 0.0}, 0.0, margin) > map.shortfall({slow, 0.0}, 0.0, margin));
  assert(std::abs(shortfall(slow) - shortfall(fast)) < 1e-10);
  assert(std::abs(shortfall(start_x) - shortfall(fast)) < 1e-10);
}

}  // namespace

int main()
{
  checkOccupiedCellsAcrossFootprint();
  checkHindKneeClearance();
  checkNarrowingPreview();
  checkProgressIntoOpening();
}
