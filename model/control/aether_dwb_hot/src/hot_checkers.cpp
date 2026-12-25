#include "aether_dwb_hot/hot_checkers.hpp"

#include <cmath>
#include <map>
#include <mutex>
#include <numbers>
#include <stdexcept>
#include <pluginlib/class_list_macros.hpp>

namespace aether_dwb_hot
{
namespace
{
using Handle = rclcpp::node_interfaces::OnSetParametersCallbackHandle;
struct Range
{
  std::string key;
  double min;
  double max;
};

Handle::SharedPtr validate(const rclcpp_lifecycle::LifecycleNode::SharedPtr & node,
  std::vector<Range> ranges)
{
  const auto valid = [](const rclcpp::Parameter & param, const Range & allowed) {
      return param.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE &&
             std::isfinite(param.as_double()) && param.as_double() >= allowed.min &&
             param.as_double() <= allowed.max;
    };
  for (const auto & range : ranges) {
    if (!valid(node->get_parameter(range.key), range)) {
      throw std::invalid_argument(range.key + " outside configured range");
    }
  }
  return node->add_on_set_parameters_callback([ranges = std::move(ranges), valid](const auto & input) {
    rcl_interfaces::msg::SetParametersResult result;
    result.successful = true;
    for (const auto & range : ranges) {
      for (const auto & param : input) {
        if (param.get_name() == range.key && !valid(param, range)) {
          result.successful = false;
          result.reason = range.key + " outside configured range";
          return result;
        }
      }
    }
    return result;
  });
}
}

std::shared_ptr<std::atomic_bool> maneuverGate(
  const std::shared_ptr<nav2_costmap_2d::Costmap2DROS> & costmap)
{
  using Key = std::weak_ptr<nav2_costmap_2d::Costmap2DROS>;
  static std::map<Key, std::weak_ptr<std::atomic_bool>, std::owner_less<Key>> gates;
  static std::mutex mutex;
  const std::lock_guard<std::mutex> lock(mutex);
  if (!costmap) {
    return std::make_shared<std::atomic_bool>(false);
  }
  std::erase_if(gates, [](const auto & item) {return item.first.expired() || item.second.expired();});
  auto & weak = gates[costmap];
  if (auto gate = weak.lock()) {
    return gate;
  }
  auto gate = std::make_shared<std::atomic_bool>(false);
  weak = gate;
  return gate;
}

void HotGoalChecker::initialize(const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
  const std::string & name, std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap)
{
  maneuver_gate_ = maneuverGate(costmap);
  SimpleGoalChecker::initialize(parent, name, std::move(costmap));
  node_ = parent;
  keys_ = {name + ".xy_goal_tolerance", name + ".yaw_goal_tolerance",
    name + ".stateful", name + ".symmetric_yaw_tolerance"};
  auto node = parent.lock();
  node->remove_on_set_parameters_callback(dyn_params_handler_.get());
  dyn_params_handler_ = validate(node,
    {{keys_[0], 0.01, 1.0}, {keys_[1], 0.01, std::numbers::pi}});
}

void HotGoalChecker::update()
{
  if (auto node = node_.lock()) {
    const auto committed = node->get_parameters(keys_);
    xy_goal_tolerance_ = committed[0].as_double();
    xy_goal_tolerance_sq_ = xy_goal_tolerance_ * xy_goal_tolerance_;
    yaw_goal_tolerance_ = committed[1].as_double();
    stateful_ = committed[2].as_bool();
    symmetric_yaw_tolerance_ = committed[3].as_bool();
  }
}

bool HotGoalChecker::isGoalReached(const geometry_msgs::msg::Pose & query,
  const geometry_msgs::msg::Pose & goal, const geometry_msgs::msg::Twist & velocity)
{
  if (maneuver_gate_->load()) {
    return false;
  }
  update();
  return SimpleGoalChecker::isGoalReached(query, goal, velocity);
}

bool HotGoalChecker::getTolerances(geometry_msgs::msg::Pose & pose, geometry_msgs::msg::Twist & velocity)
{
  update();
  return SimpleGoalChecker::getTolerances(pose, velocity);
}

void HotProgressChecker::initialize(const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
  const std::string & name)
{
  PoseProgressChecker::initialize(parent, name);
  node_ = parent;
  keys_ = {name + ".required_movement_radius", name + ".required_movement_angle",
    name + ".movement_time_allowance"};
  auto node = parent.lock();
  node->remove_on_set_parameters_callback(SimpleProgressChecker::dyn_params_handler_.get());
  SimpleProgressChecker::dyn_params_handler_.reset();
  node->remove_on_set_parameters_callback(PoseProgressChecker::dyn_params_handler_.get());
  PoseProgressChecker::dyn_params_handler_ = validate(node,
    {{keys_[0], 0.01, 1.0}, {keys_[1], 0.01, std::numbers::pi}, {keys_[2], 1.0, 60.0}});
}

bool HotProgressChecker::check(geometry_msgs::msg::PoseStamped & pose)
{
  if (auto node = node_.lock()) {
    const auto committed = node->get_parameters(keys_);
    radius_ = committed[0].as_double();
    required_movement_angle_ = committed[1].as_double();
    time_allowance_ = rclcpp::Duration::from_seconds(committed[2].as_double());
  }
  return PoseProgressChecker::check(pose);
}
}

PLUGINLIB_EXPORT_CLASS(aether_dwb_hot::HotGoalChecker, nav2_core::GoalChecker)
PLUGINLIB_EXPORT_CLASS(aether_dwb_hot::HotProgressChecker, nav2_core::ProgressChecker)
