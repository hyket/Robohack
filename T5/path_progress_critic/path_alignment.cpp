#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <memory>

#include "footprint_clearance.hpp"
#include "nav2_costmap_2d/cost_values.hpp"

#include "nav2_behaviors/timed_behavior.hpp"
#include "nav2_msgs/action/spin.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace robohack_t5
{

using nav2_behaviors::Status;

class PathAlignment : public nav2_behaviors::TimedBehavior<nav2_msgs::action::Spin>
{
  using Pose = geometry_msgs::msg::Pose2D;

  static double angleDifference(double target, double current)
  {
    return std::remainder(target - current, 2.0 * M_PI);
  }

  bool readPose(Pose & pose) const
  {
    geometry_msgs::msg::PoseStamped stamped;
    if (!nav2_util::getCurrentPose(
        stamped, *tf_, global_frame_, robot_base_frame_, transform_tolerance_))
    {
      return false;
    }
    pose.x = stamped.pose.position.x;
    pose.y = stamped.pose.position.y;
    pose.theta = tf2::getYaw(stamped.pose.orientation);
    return true;
  }

  static Pose offsetPose(const Pose & start, double heading, double forward, double lateral)
  {
    Pose pose = start;
    pose.x += forward * std::cos(heading) - lateral * std::sin(heading);
    pose.y += forward * std::sin(heading) + lateral * std::cos(heading);
    return pose;
  }

  void onConfigure() override
  {
    auto node = node_.lock();
    std::string costmap_topic, footprint_topic;
    node->get_parameter("costmap_topic", costmap_topic);
    node->get_parameter("footprint_topic", footprint_topic);
    costmap_sub_ = std::make_unique<nav2_costmap_2d::CostmapSubscriber>(node, costmap_topic);
    footprint_sub_ = std::make_unique<nav2_costmap_2d::FootprintSubscriber>(
      node, footprint_topic, *tf_, robot_base_frame_, transform_tolerance_);
  }

  void onCleanup() override
  {
    costmap_.reset();
    costmap_sub_.reset();
    footprint_sub_.reset();
    footprint_.clear();
  }

  bool refreshCollisionMap()
  {
    std_msgs::msg::Header header;
    try {
      costmap_ = costmap_sub_->getCostmap();
      return footprint_sub_->getFootprintInRobotFrame(footprint_, header) && footprint_.size() >= 3;
    } catch (const std::runtime_error &) {
      return false;
    }
  }

  bool isPoseClear(const Pose & pose) const
  {
    nav2_costmap_2d::Footprint oriented;
    nav2_costmap_2d::transformFootprint(pose.x, pose.y, pose.theta, footprint_, oriented);
    std::vector<Point> polygon;
    polygon.reserve(oriented.size());
    unsigned int min_x = costmap_->getSizeInCellsX(), min_y = costmap_->getSizeInCellsY();
    unsigned int max_x = 0, max_y = 0;
    for (const auto & point : oriented) {
      unsigned int x, y;
      if (!costmap_->worldToMap(point.x, point.y, x, y)) {
        return false;
      }
      polygon.push_back({point.x, point.y});
      min_x = std::min(min_x, x);
      min_y = std::min(min_y, y);
      max_x = std::max(max_x, x);
      max_y = std::max(max_y, y);
    }
    const double half_cell = costmap_->getResolution() / 2.0;
    for (unsigned int y = min_y; y <= max_y; ++y) {
      for (unsigned int x = min_x; x <= max_x; ++x) {
        if (costmap_->getCost(x, y) >= nav2_costmap_2d::LETHAL_OBSTACLE) {
          Point center;
          costmap_->mapToWorld(x, y, center.x, center.y);
          if (overlapsCell(polygon, center, half_cell)) {
            return false;
          }
        }
      }
    }
    return true;
  }

  bool isSweepClear(const Pose & from, const Pose & to)
  {
    const double heading_change = angleDifference(to.theta, from.theta);
    // Sample rotation as well as translation when checking the footprint.
    const double travel_estimate = std::hypot(to.x - from.x, to.y - from.y) +
      0.44 * std::abs(heading_change);
    const int steps = std::max(1, static_cast<int>(std::ceil(travel_estimate / 0.0125)));
    for (int i = 0; i <= steps; ++i) {
      const double fraction = static_cast<double>(i) / steps;
      Pose sample;
      sample.x = from.x + fraction * (to.x - from.x);
      sample.y = from.y + fraction * (to.y - from.y);
      sample.theta = from.theta + fraction * heading_change;
      if (!isPoseClear(sample)) {
        return false;
      }
    }
    return true;
  }

  // Use shifted and rotated copies only to rank maneuvers that already have a
  // collision-free nominal sweep. This leaves narrow, physically viable gaps usable.
  double poseMargin(const Pose & pose)
  {
    double margin = 0.0;
    for (double offset : {0.025, 0.05, 0.075}) {
      const double yaw_offset = offset / 0.44;
      Pose left_yaw = pose;
      Pose right_yaw = pose;
      left_yaw.theta += yaw_offset;
      right_yaw.theta -= yaw_offset;
      if (!isPoseClear(offsetPose(pose, pose.theta, 0, offset)) ||
        !isPoseClear(offsetPose(pose, pose.theta, 0, -offset)) ||
        !isPoseClear(offsetPose(pose, pose.theta, offset, 0)) ||
        !isPoseClear(offsetPose(pose, pose.theta, -offset, 0)) ||
        !isPoseClear(left_yaw) ||
        !isPoseClear(right_yaw))
      {
        break;
      }
      margin = offset;
    }
    return margin;
  }

  Status onRun(const std::shared_ptr<const nav2_msgs::action::Spin::Goal> goal) override
  {
    Pose current;
    if (!std::isfinite(goal->target_yaw) || !readPose(current) ||
      !refreshCollisionMap() || !isPoseClear(current))
    {
      return Status::FAILED;
    }
    deadline_ = clock_->now() + rclcpp::Duration(goal->time_allowance);
    const double route_turn = angleDifference(goal->target_yaw, 0.0);
    const double route_heading = current.theta + route_turn;
    const double initial_margin = poseMargin(current);
    if (!selectManeuver(current, current, route_heading, initial_margin)) {
      // Some wedged approaches need a short turn away from the path before a
      // sidestep or retreat will fit. Re-align with the route after repositioning.
      bool found = false;
      const double sign = std::copysign(1.0, route_turn);
      for (double offset : {-0.16, 0.16, -0.30, 0.30}) {
        Pose pivot = current;
        pivot.theta += sign * offset;
        if (isSweepClear(current, pivot) && selectManeuver(current, pivot, route_heading, initial_margin)) {
          found = true;
          break;
        }
      }
      if (!found) {
        // Keep retreat on the same action server and command publisher as alignment.
        const Pose retreat = offsetPose(current, current.theta, -0.20, 0.0);
        if (!isSweepClear(current, retreat)) {
          RCLCPP_WARN(logger_, "No collision-free reposition, turn, advance or retreat");
          return Status::FAILED;
        }
        waypoints_ = {current, retreat, retreat, retreat};
      }
    }
    next_ = 0;
    RCLCPP_INFO(logger_, "Path recovery: pivot %.2f rad, reposition %.2f m, turn %.2f rad, advance %.2f m",
      angleDifference(waypoints_[0].theta, current.theta),
      std::hypot(waypoints_[1].x - current.x, waypoints_[1].y - current.y),
      angleDifference(waypoints_[2].theta, waypoints_[1].theta),
      std::hypot(waypoints_[3].x - waypoints_[2].x, waypoints_[3].y - waypoints_[2].y));
    return Status::SUCCEEDED;
  }

  bool selectManeuver(const Pose & current, const Pose & pivot, double route_heading, double initial_margin)
  {
    const double route_turn = angleDifference(route_heading, current.theta);
    const double bounded_turn = std::clamp(route_turn, -0.75, 0.75);
    double best = -std::numeric_limits<double>::infinity();
    for (double retreat : {0.0, 0.14, 0.28}) {
      for (double lateral : {0.0, -0.08, 0.08, -0.16, 0.16}) {
        const Pose stage = offsetPose(pivot, route_heading, -retreat, lateral);
        if (!isSweepClear(pivot, stage)) {
          continue;
        }
        for (double turn_fraction : {1.0, 0.5, 0.0}) {
          Pose aligned = stage;
          aligned.theta = current.theta + bounded_turn * turn_fraction;
          if (!isSweepClear(stage, aligned)) {
            continue;
          }
          for (double advance : {0.34, 0.22, 0.14}) {
            const Pose end = offsetPose(aligned, route_heading, advance, 0.0);
            if (!isSweepClear(aligned, end)) {
              continue;
            }
            const Pose mid = offsetPose(aligned, route_heading, 0.5 * advance, 0.0);
            const double margin = std::min(poseMargin(mid), poseMargin(end));
            const double yaw_error = std::abs(angleDifference(route_heading, aligned.theta));
            if (advance - retreat < 0.04 && margin <= initial_margin &&
              std::abs(route_turn) - yaw_error < 0.12)
            {
              continue;
            }
            const double score = advance - retreat + 3.0 * margin -
              0.35 * std::hypot(retreat, lateral) - 0.20 * yaw_error;
            if (score > best) {
              best = score;
              waypoints_ = {pivot, stage, aligned, end};
            }
          }
        }
      }
    }
    return std::isfinite(best);
  }

  Status onCycleUpdate() override
  {
    Pose current;
    if (clock_->now() >= deadline_ || !readPose(current) ||
      !refreshCollisionMap() || !isPoseClear(current))
    {
      stopRobot();
      return Status::FAILED;
    }
    const auto & target = waypoints_[next_];
    const double dx = target.x - current.x;
    const double dy = target.y - current.y;
    const double distance = std::hypot(dx, dy);
    const double error = angleDifference(target.theta, current.theta);
    const bool translate = distance > 0.018;
    const bool rotate = std::abs(error) > 0.035;
    if (!translate && !rotate) {
      ++next_;
      stopRobot();
      return next_ == waypoints_.size() ? Status::SUCCEEDED : Status::RUNNING;
    }

    Pose sweep_target = target;
    if (!translate) {
      sweep_target.x = current.x;
      sweep_target.y = current.y;
    }
    if (!isSweepClear(current, sweep_target)) {
      stopRobot();
      return Status::FAILED;
    }

    geometry_msgs::msg::Twist command;
    if (translate) {
      const double speed = std::clamp(distance, 0.025, 0.065);
      const double gain = speed / distance;
      // Track both position and heading along the same interpolated sweep we tested.
      command.linear.x = gain * (dx * std::cos(current.theta) + dy * std::sin(current.theta));
      command.linear.y = gain * (-dx * std::sin(current.theta) + dy * std::cos(current.theta));
      command.angular.z = std::clamp(gain * error, -0.24, 0.24);
    } else {
      command.angular.z = std::copysign(std::clamp(std::abs(error), 0.08, 0.24), error);
    }
    vel_pub_->publish(command);
    return Status::RUNNING;
  }

  std::unique_ptr<nav2_costmap_2d::CostmapSubscriber> costmap_sub_;
  std::unique_ptr<nav2_costmap_2d::FootprintSubscriber> footprint_sub_;
  std::shared_ptr<nav2_costmap_2d::Costmap2D> costmap_;
  nav2_costmap_2d::Footprint footprint_;
  std::array<Pose, 4> waypoints_;
  std::size_t next_ = 0;
  rclcpp::Time deadline_{0, 0, RCL_ROS_TIME};
};

}  // namespace robohack_t5

PLUGINLIB_EXPORT_CLASS(robohack_t5::PathAlignment, nav2_core::Behavior)
