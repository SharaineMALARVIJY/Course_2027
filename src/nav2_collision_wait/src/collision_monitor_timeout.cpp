#include <algorithm>
#include <chrono>
#include <cmath>
#include <optional>
#include <string>

#include "behaviortree_cpp/bt_factory.h"
#include "behaviortree_cpp/condition_node.h"
#include "geometry_msgs/msg/twist.hpp"
#include "nav2_msgs/msg/collision_monitor_state.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"

namespace nav2_collision_wait
{

class CollisionMonitorTimeout : public BT::ConditionNode
{
public:
  CollisionMonitorTimeout(const std::string & name, const BT::NodeConfig & config)
  : BT::ConditionNode(name, config)
  {
    auto node = config.blackboard->get<rclcpp::Node::SharedPtr>("node");
    group_ = node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false);
    executor_.add_callback_group(group_, node->get_node_base_interface());

    rclcpp::SubscriptionOptions options;
    options.callback_group = group_;
    input_ = node->create_subscription<Twist>(
      "cmd_vel_smoothed", 1, [this](const Twist & command) {
        input_moving_ = moving(command);
        input_stamp_ = Clock::now();
      }, options);
    output_ = node->create_subscription<Twist>(
      "cmd_vel_collision_checked", 1, [this](const Twist & command) {
        output_stopped_ = !moving(command);
        if (!output_stopped_) {
          blocked_since_.reset();
        }
      }, options);
    state_ = node->create_subscription<MonitorState>(
      "collision_monitor_state", 1, [this](const MonitorState & state) {
        obstacle_ = state.action_type != MonitorState::DO_NOTHING &&
          !state.polygon_name.empty() && state.polygon_name != "invalid source";
        if (!obstacle_) {
          blocked_since_.reset();
        }
      }, options);
  }

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<double>("wait_seconds", 1.0, "Temps d’arrêt avant récupération"),
      BT::OutputPort<bool>("blocked"),
      BT::OutputPort<bool>("timed_out")
    };
  }

  BT::NodeStatus tick() override
  {
    executor_.spin_some();

    using namespace std::chrono_literals;
    const auto now = Clock::now();
    const bool blocked = obstacle_ && output_stopped_ && input_moving_ &&
      now - input_stamp_ < 250ms;
    if (!blocked) {
      blocked_since_.reset();
    } else if (!blocked_since_) {
      blocked_since_ = now;
    }

    const double wait_seconds = getInput<double>("wait_seconds").value();
    const bool timed_out = blocked_since_ &&
      now - *blocked_since_ >= std::chrono::duration<double>(wait_seconds);
    setOutput("blocked", blocked);
    setOutput("timed_out", timed_out);
    if (timed_out) {
      blocked_since_.reset();
      return BT::NodeStatus::SUCCESS;
    }
    return BT::NodeStatus::FAILURE;
  }

private:
  using Clock = std::chrono::steady_clock;
  using Twist = geometry_msgs::msg::Twist;
  using MonitorState = nav2_msgs::msg::CollisionMonitorState;

  static bool moving(const Twist & command)
  {
    return std::abs(command.linear.x) > 0.001 || std::abs(command.angular.z) > 0.001;
  }

  rclcpp::CallbackGroup::SharedPtr group_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  rclcpp::Subscription<Twist>::SharedPtr input_, output_;
  rclcpp::Subscription<MonitorState>::SharedPtr state_;
  bool input_moving_{false};
  bool output_stopped_{false};
  bool obstacle_{false};
  Clock::time_point input_stamp_{};
  std::optional<Clock::time_point> blocked_since_;
};

class AcceptDifferentPath : public BT::ConditionNode
{
public:
  using Path = nav_msgs::msg::Path;

  AcceptDifferentPath(const std::string & name, const BT::NodeConfig & config)
  : BT::ConditionNode(name, config) {}

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<Path>("current"),
      BT::InputPort<Path>("candidate"),
      BT::OutputPort<Path>("path")
    };
  }

  BT::NodeStatus tick() override
  {
    const auto current = getInput<Path>("current");
    const auto candidate = getInput<Path>("candidate");
    if (!current || !candidate || candidate->poses.empty() ||
      current->header.frame_id != candidate->header.frame_id)
    {
      return BT::NodeStatus::FAILURE;
    }

    // Le planificateur réhorodate le chemin même si sa géométrie est identique.
    if (std::equal(
        current->poses.begin(), current->poses.end(),
        candidate->poses.begin(), candidate->poses.end(),
        [](const auto & a, const auto & b) {return samePose(a.pose, b.pose);}))
    {
      return BT::NodeStatus::FAILURE;
    }

    setOutput("path", *candidate);
    return BT::NodeStatus::SUCCESS;
  }

private:
  static bool samePose(const geometry_msgs::msg::Pose & a, const geometry_msgs::msg::Pose & b)
  {
    const auto yaw = [](const auto & q) {
        return std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
      };
    const double separation = std::hypot(a.position.x - b.position.x, a.position.y - b.position.y);
    // Le sinus du demi-angle compare aussi correctement autour de ±pi.
    return separation <= 0.001 && std::abs(std::sin((yaw(a.orientation) - yaw(b.orientation)) / 2.0))
           <= 0.0005;
  }
};

}  // namespace nav2_collision_wait

BT_REGISTER_NODES(factory)
{
  factory.registerNodeType<nav2_collision_wait::CollisionMonitorTimeout>("CollisionMonitorTimeout");
  factory.registerNodeType<nav2_collision_wait::AcceptDifferentPath>("AcceptDifferentPath");
}
