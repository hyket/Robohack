#include <algorithm>
#include <array>
#include <cmath>
#include <memory>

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

  bool isSweepClear(const Pose & from, const Pose & to)
  {
    const double heading_change = angleDifference(to.theta, from.theta);
    const int steps = std::max(1, static_cast<int>(std::ceil(std::max(
      std::hypot(to.x - from.x, to.y - from.y) / 0.02, std::abs(heading_change) / 0.04))));
    Pose sample;
    for (int i = 0; i <= steps; ++i) {
      const double fraction = static_cast<double>(i) / steps;
      sample.x = from.x + fraction * (to.x - from.x);
      sample.y = from.y + fraction * (to.y - from.y);
      sample.theta = from.theta + fraction * heading_change;
      if (!collision_checker_->isCollisionFree(sample, i == 0)) {
        return false;
      }
    }
    return true;
  }

  Status onRun(const std::shared_ptr<const nav2_msgs::action::Spin::Goal> goal) override
  {
    Pose current;
    if (!std::isfinite(goal->target_yaw) || !readPose(current)) {
      return Status::FAILED;
    }
    initial_heading_ = current.theta;
    deadline_ = clock_->now() + rclcpp::Duration(goal->time_allowance);
    // A route that doubles back must not trigger an about-face in a tight passage.
    const double requested_turn = std::clamp(angleDifference(goal->target_yaw, 0.0), -0.75, 0.75);
    if (selectManeuver(current, requested_turn)) {
      return Status::SUCCEEDED;
    }

    // A partial turn can improve the next approach when the full turn is blocked.
    for (const double partial : {0.55, 0.30}) {
      if (std::abs(requested_turn) > partial + 0.08 &&
        selectManeuver(current, std::copysign(partial, requested_turn)))
      {
        return Status::SUCCEEDED;
      }
    }
    RCLCPP_WARN(logger_, "No collision-free path alignment maneuver");
    return Status::FAILED;
  }

  bool selectManeuver(const Pose & current, double angle)
  {
    target_heading_ = current.theta + angle;
    Pose turn = current;
    turn.theta = target_heading_;
    if (isSweepClear(current, turn)) {
      translating_ = false;
      RCLCPP_INFO(logger_, "Aligning in place: %.2f rad", angle);
      return true;
    }

    const double cos_yaw = std::cos(current.theta);
    const double sin_yaw = std::sin(current.theta);
    // Search both sides and behind the robot. Use the nearest position with room to turn.
    constexpr double diagonal = 0.7071067811865476;
    constexpr std::array<std::array<double, 2>, 5> directions{{
      {0.0, -1.0}, {0.0, 1.0}, {-1.0, 0.0}, {-diagonal, -diagonal}, {-diagonal, diagonal}}};
    for (const double distance : {0.10, 0.16, 0.22, 0.28}) {
      for (const auto & direction : directions) {
        Pose offset = current;
        offset.x += distance * (direction[0] * cos_yaw - direction[1] * sin_yaw);
        offset.y += distance * (direction[0] * sin_yaw + direction[1] * cos_yaw);
        turn = offset;
        turn.theta = target_heading_;
        if (isSweepClear(current, offset) && isSweepClear(offset, turn)) {
          translation_target_ = offset;
          translating_ = true;
          RCLCPP_INFO(logger_, "Making %.2f m of room before turning %.2f rad", distance, angle);
          return true;
        }
      }
    }
    return false;
  }

  Status onCycleUpdate() override
  {
    Pose current;
    if (clock_->now() >= deadline_ || !readPose(current)) {
      stopRobot();
      return Status::FAILED;
    }

    geometry_msgs::msg::Twist cmd;
    if (translating_) {
      const double dx = translation_target_.x - current.x;
      const double dy = translation_target_.y - current.y;
      const double distance = std::hypot(dx, dy);
      if (distance > 0.025) {
        if (!isSweepClear(current, translation_target_)) {
          stopRobot();
          return Status::FAILED;
        }
        const double speed = std::clamp(distance, 0.04, 0.06);
        const double cos_yaw = std::cos(current.theta);
        const double sin_yaw = std::sin(current.theta);
        cmd.linear.x = speed * (dx * cos_yaw + dy * sin_yaw) / distance;
        cmd.linear.y = speed * (-dx * sin_yaw + dy * cos_yaw) / distance;
        cmd.angular.z = std::clamp(angleDifference(initial_heading_, current.theta), -0.12, 0.12);
        vel_pub_->publish(cmd);
        return Status::RUNNING;
      }
      translating_ = false;
      stopRobot();
      return Status::RUNNING;
    }

    const double error = angleDifference(target_heading_, current.theta);
    if (std::abs(error) <= 0.08) {
      stopRobot();
      return Status::SUCCEEDED;
    }
    Pose turn = current;
    turn.theta = target_heading_;
    if (!isSweepClear(current, turn)) {
      stopRobot();
      return Status::FAILED;
    }
    cmd.angular.z = std::copysign(std::clamp(std::abs(error), 0.12, 0.24), error);
    vel_pub_->publish(cmd);
    return Status::RUNNING;
  }

  bool translating_ = false;
  Pose translation_target_;
  double initial_heading_ = 0.0;
  double target_heading_ = 0.0;
  rclcpp::Time deadline_{0, 0, RCL_ROS_TIME};
};

}  // namespace robohack_t5

PLUGINLIB_EXPORT_CLASS(robohack_t5::PathAlignment, nav2_core::Behavior)
