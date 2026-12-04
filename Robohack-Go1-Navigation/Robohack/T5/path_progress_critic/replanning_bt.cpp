#include <cmath>
#include <limits>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>

#include "behaviortree_cpp_v3/action_node.h"
#include "behaviortree_cpp_v3/bt_factory.h"
#include "behaviortree_cpp_v3/decorator_node.h"
#include "nav2_behavior_tree/bt_action_node.hpp"
#include "nav2_msgs/action/spin.hpp"
#include "nav2_util/robot_utils.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2/utils.h"

namespace robohack_t5
{

class PlanCheckInterval : public BT::DecoratorNode
{
public:
  PlanCheckInterval(const std::string & name, const BT::NodeConfiguration & config)
  : BT::DecoratorNode(name, config),
    node_(config.blackboard->get<rclcpp::Node::SharedPtr>("node"))
  {
    double seconds;
    if (!getInput("seconds", seconds) || !std::isfinite(seconds) || seconds <= 0.0) {
      throw std::invalid_argument("PlanCheckInterval requires a positive interval in seconds");
    }
    interval_ = rclcpp::Duration::from_seconds(seconds);
  }

  static BT::PortsList providedPorts()
  {
    return {BT::InputPort<double>("seconds")};
  }

  BT::NodeStatus tick() override
  {
    const auto now = node_->now();
    if (status() == BT::NodeStatus::IDLE) {
      last_check_.reset();
    }
    setStatus(BT::NodeStatus::RUNNING);

    // Keep ticking an active request. Throttle new checks with the ROS clock.
    if (child_node_->status() != BT::NodeStatus::RUNNING) {
      if (last_check_ && now >= *last_check_ && now - *last_check_ < interval_) {
        return BT::NodeStatus::RUNNING;
      }
      last_check_ = now;
    }
    return child_node_->executeTick();
  }

private:
  rclcpp::Node::SharedPtr node_;
  rclcpp::Duration interval_{0, 0};
  std::optional<rclcpp::Time> last_check_;
};

class ResetNavigationPath : public BT::SyncActionNode
{
public:
  using BT::SyncActionNode::SyncActionNode;

  static BT::PortsList providedPorts()
  {
    return {BT::OutputPort<nav_msgs::msg::Path>("path")};
  }

  BT::NodeStatus tick() override
  {
    setOutput("path", nav_msgs::msg::Path{});
    return BT::NodeStatus::SUCCESS;
  }
};

class SurveyPose : public BT::SyncActionNode
{
public:
  using BT::SyncActionNode::SyncActionNode;

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<double>("x"), BT::InputPort<double>("y"), BT::InputPort<double>("yaw"),
      BT::OutputPort<geometry_msgs::msg::PoseStamped>("pose")
    };
  }

  BT::NodeStatus tick() override
  {
    double x, y, yaw;
    if (!getInput("x", x) || !getInput("y", y) || !getInput("yaw", yaw) ||
      !std::isfinite(x) || !std::isfinite(y) || !std::isfinite(yaw))
    {
      return BT::NodeStatus::FAILURE;
    }
    geometry_msgs::msg::PoseStamped pose;
    pose.header.frame_id = "map";
    pose.pose.position.x = x;
    pose.pose.position.y = y;
    pose.pose.orientation.z = std::sin(0.5 * yaw);
    pose.pose.orientation.w = std::cos(0.5 * yaw);
    setOutput("pose", pose);
    return BT::NodeStatus::SUCCESS;
  }
};

struct SavedPath
{
  nav_msgs::msg::Path path;
  geometry_msgs::msg::PoseStamped goal;
};

class RememberPath : public BT::SyncActionNode
{
public:
  using BT::SyncActionNode::SyncActionNode;

  static BT::PortsList providedPorts()
  {
    return {BT::InputPort<nav_msgs::msg::Path>("path"),
      BT::InputPort<geometry_msgs::msg::PoseStamped>("goal")};
  }

  BT::NodeStatus tick() override
  {
    SavedPath saved;
    if (!getInput("path", saved.path) || !getInput("goal", saved.goal)) {
      return BT::NodeStatus::FAILURE;
    }
    config().blackboard->set("alignment_path", std::move(saved));
    return BT::NodeStatus::SUCCESS;
  }
};

class AlignWithPath : public nav2_behavior_tree::BtActionNode<nav2_msgs::action::Spin>
{
public:
  AlignWithPath(const std::string & name, const BT::NodeConfiguration & config)
  : BtActionNode(name, "align_with_path", config),
    tf_(config.blackboard->get<std::shared_ptr<tf2_ros::Buffer>>("tf_buffer"))
  {}

  static BT::PortsList providedPorts()
  {
    return providedBasicPorts({BT::InputPort<geometry_msgs::msg::PoseStamped>("goal")});
  }

  void on_tick() override
  {
    SavedPath saved;
    geometry_msgs::msg::PoseStamped goal;
    geometry_msgs::msg::PoseStamped pose;
    if (!getInput("goal", goal) || !config().blackboard->get("alignment_path", saved) ||
      saved.goal != goal || saved.path.poses.size() < 2 || saved.path.header.frame_id.empty() ||
      !nav2_util::getCurrentPose(pose, *tf_, saved.path.header.frame_id, "trunk", 0.1))
    {
      RCLCPP_DEBUG(node_->get_logger(), "Skipping path recovery: no current path or robot pose");
      should_send_goal_ = false;
      return;
    }

    const auto & path = saved.path;
    std::size_t nearest = 0;
    double best_distance = std::numeric_limits<double>::infinity();
    for (std::size_t i = 0; i < path.poses.size(); ++i) {
      const auto & point = path.poses[i].pose.position;
      const double distance = std::hypot(point.x - pose.pose.position.x,
        point.y - pose.pose.position.y);
      if (distance < best_distance) {
        best_distance = distance;
        nearest = i;
      }
    }

    std::size_t ahead = nearest;
    double length = 0.0;
    while (ahead + 1 < path.poses.size() && length < 0.35) {
      const auto & from = path.poses[ahead].pose.position;
      const auto & to = path.poses[++ahead].pose.position;
      length += std::hypot(to.x - from.x, to.y - from.y);
    }
    const auto & from = path.poses[nearest].pose.position;
    const auto & to = path.poses[ahead].pose.position;
    if (std::hypot(to.x - from.x, to.y - from.y) < 0.08) {
      should_send_goal_ = false;
      return;
    }

    const double heading = std::atan2(to.y - from.y, to.x - from.x);
    const double error = std::remainder(heading - tf2::getYaw(pose.pose.orientation), 2.0 * M_PI);
    if (!std::isfinite(error)) {
      should_send_goal_ = false;
      return;
    }
    // Even when aligned, a short checked translation can clear a blocked path.
    goal_.target_yaw = error;
    goal_.time_allowance = rclcpp::Duration::from_seconds(30.0);
    increment_recovery_count();
  }

private:
  std::shared_ptr<tf2_ros::Buffer> tf_;
};

}  // namespace robohack_t5

BT_REGISTER_NODES(factory)
{
  factory.registerNodeType<robohack_t5::PlanCheckInterval>("PlanCheckInterval");
  factory.registerNodeType<robohack_t5::ResetNavigationPath>("ResetNavigationPath");
  factory.registerNodeType<robohack_t5::SurveyPose>("SurveyPose");
  factory.registerNodeType<robohack_t5::RememberPath>("RememberPath");
  factory.registerNodeType<robohack_t5::AlignWithPath>("AlignWithPath");
}
