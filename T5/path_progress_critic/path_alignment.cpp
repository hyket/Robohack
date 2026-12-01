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
  static constexpr double forward_step_ = 0.16;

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
    deadline_ = clock_->now() + rclcpp::Duration(goal->time_allowance);
    advance_after_turn_ = false;
    // A route that doubles back must not trigger an about-face in a tight passage.
    const double requested_turn = std::clamp(angleDifference(goal->target_yaw, 0.0), -0.75, 0.75);
    if (selectTurnAndAdvance(current, requested_turn)) {
      return Status::SUCCEEDED;
    }

    // Test smaller turns and both sides of the route before moving away from it.
    const double sign = std::copysign(1.0, requested_turn);
    for (const double angle : {0.18, 0.30, 0.55, 0.75}) {
      if (selectTurnAndAdvance(current, sign * angle) ||
        selectTurnAndAdvance(current, -sign * angle))
      {
        return Status::SUCCEEDED;
      }
    }
    if (std::abs(requested_turn) >= 0.15) {
      target_heading_ = current.theta + requested_turn;
      if (selectTranslation(current, true)) {
        return Status::SUCCEEDED;
      }
    }
    target_heading_ = current.theta;
    return selectTranslation(current, false) ? Status::SUCCEEDED : Status::FAILED;
  }

  static Pose forwardTarget(const Pose & pose)
  {
    Pose target = pose;
    target.x += forward_step_ * std::cos(pose.theta);
    target.y += forward_step_ * std::sin(pose.theta);
    return target;
  }

  bool selectTurnAndAdvance(const Pose & current, double angle)
  {
    Pose turn = current;
    turn.theta += angle;
    if (!isSweepClear(current, turn) || !isSweepClear(turn, forwardTarget(turn))) {
      return false;
    }
    target_heading_ = turn.theta;
    translating_ = false;
    advance_after_turn_ = true;
    RCLCPP_INFO(logger_, "Path recovery: turn in place %.2f rad, then move forward %.2f m",
      angle, forward_step_);
    return true;
  }

  bool selectTranslation(const Pose & current, bool turn_after_translation)
  {
    const double cos_yaw = std::cos(current.theta);
    const double sin_yaw = std::sin(current.theta);
    constexpr double diagonal = 0.7071067811865476;
    constexpr std::array<std::array<double, 2>, 8> directions{{
      {1.0, 0.0}, {diagonal, -diagonal}, {diagonal, diagonal},
      {0.0, -1.0}, {0.0, 1.0}, {-diagonal, -diagonal}, {-diagonal, diagonal}, {-1.0, 0.0}}};
    for (const double distance : {0.10, 0.16, 0.22, 0.28}) {
      for (const auto & direction : directions) {
        Pose offset = current;
        offset.x += distance * (direction[0] * cos_yaw - direction[1] * sin_yaw);
        offset.y += distance * (direction[0] * sin_yaw + direction[1] * cos_yaw);
        Pose turn = offset;
        turn.theta = target_heading_;
        if (isSweepClear(current, offset) &&
          (!turn_after_translation || isSweepClear(offset, turn)))
        {
          translation_target_ = offset;
          translating_ = true;
          turn_after_translation_ = turn_after_translation;
          RCLCPP_INFO(
            logger_, "Path recovery translation: forward %.2f m, lateral %.2f m, turn %.2f rad",
            distance * direction[0], distance * direction[1],
            angleDifference(target_heading_, current.theta));
          return true;
        }
      }
    }
    if (!turn_after_translation) {
      RCLCPP_WARN(logger_, "No collision-free path recovery translation");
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
        Pose translation = translation_target_;
        translation.theta = current.theta;
        if (!isSweepClear(current, translation)) {
          RCLCPP_WARN(logger_, "Path recovery translation is now blocked");
          stopRobot();
          return Status::FAILED;
        }
        const double speed = std::clamp(distance, 0.04, 0.06);
        const double cos_yaw = std::cos(current.theta);
        const double sin_yaw = std::sin(current.theta);
        cmd.linear.x = speed * (dx * cos_yaw + dy * sin_yaw) / distance;
        cmd.linear.y = speed * (-dx * sin_yaw + dy * cos_yaw) / distance;
        vel_pub_->publish(cmd);
        return Status::RUNNING;
      }
      translating_ = false;
      stopRobot();
      return turn_after_translation_ ? Status::RUNNING : Status::SUCCEEDED;
    }

    const double error = angleDifference(target_heading_, current.theta);
    if (std::abs(error) <= (advance_after_turn_ ? 0.04 : 0.08)) {
      stopRobot();
      if (advance_after_turn_) {
        translation_target_ = forwardTarget(current);
        advance_after_turn_ = false;
        translating_ = true;
        turn_after_translation_ = false;
        return Status::RUNNING;
      }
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
  bool turn_after_translation_ = false;
  bool advance_after_turn_ = false;
  Pose translation_target_;
  double target_heading_ = 0.0;
  rclcpp::Time deadline_{0, 0, RCL_ROS_TIME};
};

}  // namespace robohack_t5

PLUGINLIB_EXPORT_CLASS(robohack_t5::PathAlignment, nav2_core::Behavior)
