#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <vector>

#include "dwb_core/trajectory_critic.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace robohack_t5
{

class PathProgressCritic : public dwb_core::TrajectoryCritic
{
public:
  void onInit() override
  {
    const auto node = node_.lock();
    if (!node) {
      throw std::runtime_error("PathProgress could not obtain the controller node");
    }
    // Share the position tolerance with RotateToGoal so final alignment stays unpenalized.
    node->get_parameter(dwb_plugin_name_ + ".xy_goal_tolerance", goal_tolerance_);
  }

  bool prepare(
    const geometry_msgs::msg::Pose2D & pose, const nav_2d_msgs::msg::Twist2D &,
    const geometry_msgs::msg::Pose2D & goal, const nav_2d_msgs::msg::Path2D & path) override
  {
    segments_.clear();
    progress_budget_ = 0.0;
    alignment_enabled_ = false;
    if (std::hypot(goal.x - pose.x, goal.y - pose.y) <= goal_tolerance_) {
      return true;
    }

    double length = 0.0;
    for (std::size_t i = 1; i < path.poses.size(); ++i) {
      const auto & start = path.poses[i - 1];
      const auto & end = path.poses[i];
      const double dx = end.x - start.x;
      const double dy = end.y - start.y;
      const double segment_length = std::hypot(dx, dy);
      if (std::isfinite(segment_length) && segment_length > 1e-6) {
        segments_.push_back({start.x, start.y, dx / segment_length, dy / segment_length,
          length, segment_length});
        length += segment_length;
      }
    }

    start_progress_ = projectAlongPath(pose, 0.0, length);
    if (length > 0.08) {
      const double lookahead = std::min(length, start_progress_ + 0.35);
      for (const auto & segment : segments_) {
        if (segment.start_distance + segment.length >= lookahead) {
          path_heading_ = std::atan2(segment.unit_y, segment.unit_x);
          alignment_enabled_ = true;
          break;
        }
      }
    }
    // The configured DWB horizon is 1.7 s at up to 0.18 m/s. Restrict the endpoint
    // projection to the immediate path so it cannot jump to a nearby later leg.
    progress_budget_ = std::min(0.35, length - start_progress_);
    return true;
  }

  double scoreTrajectory(const dwb_msgs::msg::Trajectory2D & trajectory) override
  {
    if (progress_budget_ <= 0.0 || trajectory.poses.empty()) {
      return 0.0;
    }

    const double target = start_progress_ + progress_budget_;
    const double reached = projectAlongPath(trajectory.poses.back(), start_progress_, target);
    const double heading_error = std::abs(std::remainder(
      trajectory.poses.back().theta - path_heading_, 2.0 * M_PI));
    // Prefer a consistent body orientation towards the upcoming path segment.
    const double heading_cost = alignment_enabled_ ? 0.12 * heading_error : 0.0;
    return std::max(0.0, target - reached) + heading_cost;
  }

private:
  struct Segment
  {
    double x;
    double y;
    double unit_x;
    double unit_y;
    double start_distance;
    double length;
  };

  double projectAlongPath(
    const geometry_msgs::msg::Pose2D & pose, double from, double to) const
  {
    double best_distance_sq = std::numeric_limits<double>::infinity();
    double best_progress = from;
    for (const auto & segment : segments_) {
      if (segment.start_distance + segment.length < from) {
        continue;
      }
      if (segment.start_distance > to) {
        break;
      }

      const double dx = pose.x - segment.x;
      const double dy = pose.y - segment.y;
      const double progress = std::clamp(
        segment.start_distance + dx * segment.unit_x + dy * segment.unit_y,
        std::max(from, segment.start_distance),
        std::min(to, segment.start_distance + segment.length));
      const double along = progress - segment.start_distance;
      const double error_x = dx - along * segment.unit_x;
      const double error_y = dy - along * segment.unit_y;
      const double distance_sq = error_x * error_x + error_y * error_y;
      if (distance_sq < best_distance_sq) {
        best_distance_sq = distance_sq;
        best_progress = progress;
      }
    }
    return best_progress;
  }

  std::vector<Segment> segments_;
  double goal_tolerance_ = 0.25;
  double start_progress_ = 0.0;
  double progress_budget_ = 0.0;
  double path_heading_ = 0.0;
  bool alignment_enabled_ = false;
};

}  // namespace robohack_t5

PLUGINLIB_EXPORT_CLASS(robohack_t5::PathProgressCritic, dwb_core::TrajectoryCritic)
