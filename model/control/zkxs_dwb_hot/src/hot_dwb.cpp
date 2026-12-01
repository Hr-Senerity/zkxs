#include "zkxs_dwb_hot/hot_dwb.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>

#include <pluginlib/class_list_macros.hpp>

namespace zkxs_dwb_hot
{
namespace
{

bool valid_scale(const rclcpp::Parameter & parameter)
{
  if (parameter.get_type() != rclcpp::ParameterType::PARAMETER_DOUBLE ||
    !std::isfinite(parameter.as_double()))
  {
    return false;
  }
  const auto & key = parameter.get_name();
  const bool collision = key.ends_with(".BaseObstacle.scale") ||
    key.ends_with(".ObstacleFootprint.scale");
  return collision ? parameter.as_double() >= 0.02 : parameter.as_double() >= 0.0;
}

}  // namespace

void HotDwbLocalPlanner::configure(
  const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent, std::string name,
  std::shared_ptr<tf2_ros::Buffer> tf,
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap)
{
  DWBLocalPlanner::configure(parent, name, std::move(tf), std::move(costmap));
  trackCriticScales(parent.lock(), name);
}

void HotDwbLocalPlanner::trackCriticScales(
  const rclcpp_lifecycle::LifecycleNode::SharedPtr & node, const std::string & name)
{
  keys_.clear();
  scales_.clear();
  for (const auto & critic : critics_) {
    const auto key = name + "." + critic->getName() + ".scale";
    const auto parameter = node->get_parameter(key);
    if (!valid_scale(parameter)) {
      throw std::invalid_argument(key + " is invalid; collision scales must be at least 0.02");
    }
    keys_.push_back(key);
    scales_.push_back(parameter.as_double());
  }
  validate_ = node->add_on_set_parameters_callback([this](const auto & parameters) {
    rcl_interfaces::msg::SetParametersResult result;
    result.successful = true;
    for (const auto & parameter : parameters) {
      if (std::find(keys_.begin(), keys_.end(), parameter.get_name()) != keys_.end() &&
        !valid_scale(parameter))
      {
        result.successful = false;
        result.reason = parameter.get_name() + " is invalid; collision scales must be at least 0.02";
        break;
      }
    }
    return result;
  });
  commit_ = node->add_post_set_parameters_callback([this](const auto & parameters) {
    const std::lock_guard<std::mutex> guard(scales_mutex_);
    for (const auto & parameter : parameters) {
      const auto key = std::find(keys_.begin(), keys_.end(), parameter.get_name());
      if (key != keys_.end()) {
        scales_[static_cast<std::size_t>(key - keys_.begin())] = parameter.as_double();
      }
    }
  });
}

void HotDwbLocalPlanner::cleanup()
{
  commit_.reset();
  validate_.reset();
  DWBLocalPlanner::cleanup();
}

void HotDwbLocalPlanner::applyCriticScales()
{
  // Only the controller cycle changes critic objects. Updates commit to this
  // separate buffer, so an in-flight evaluation sees the same set of weights.
  const std::lock_guard<std::mutex> guard(scales_mutex_);
  for (std::size_t i = 0; i < scales_.size(); ++i) {
    critics_[i]->setScale(scales_[i]);
  }
}

nav_2d_msgs::msg::Twist2DStamped HotDwbLocalPlanner::computeVelocityCommands(
  const nav_2d_msgs::msg::Pose2DStamped & pose,
  const nav_2d_msgs::msg::Twist2D & velocity,
  std::shared_ptr<dwb_msgs::msg::LocalPlanEvaluation> & results)
{
  applyCriticScales();
  return DWBLocalPlanner::computeVelocityCommands(pose, velocity, results);
}

}  // namespace zkxs_dwb_hot

PLUGINLIB_EXPORT_CLASS(zkxs_dwb_hot::HotDwbLocalPlanner, nav2_core::Controller)
