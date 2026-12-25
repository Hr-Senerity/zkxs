#include "aether_dwb_hot/translation_first.hpp"

#include <cmath>
#include <limits>
#include <stdexcept>

#include <nav2_util/node_utils.hpp>
#include <pluginlib/class_list_macros.hpp>

namespace aether_dwb_hot
{

void TranslationFirstTrajectoryGenerator::initialize(
  const nav2_util::LifecycleNode::SharedPtr & node, const std::string & plugin_name)
{
  StandardTrajectoryGenerator::initialize(node, plugin_name);
  const auto parameter = plugin_name + ".max_vel_theta_moving";
  nav2_util::declare_parameter_if_not_declared(
    node, parameter, rclcpp::ParameterValue(std::numeric_limits<double>::max()));
  max_moving_yaw_ = node->get_parameter(parameter).as_double();
  if (!std::isfinite(max_moving_yaw_) || max_moving_yaw_ <= 0.0) {
    throw std::invalid_argument("max_vel_theta_moving must be positive and finite");
  }
}

std::vector<double> TranslationFirstTrajectoryGenerator::getTimeSteps(
  const nav_2d_msgs::msg::Twist2D & cmd_vel)
{
  auto steps = StandardTrajectoryGenerator::getTimeSteps(cmd_vel);
  // 零目标速度按空间采样时只有一步，会漏掉停车前的残余位移。
  constexpr double max_pivot_step = 0.025;
  if (sampling_ != Sampling::Normal && steps.front() > max_pivot_step) {
    const auto count = static_cast<std::size_t>(std::ceil(sim_time_ / max_pivot_step));
    steps.assign(count, sim_time_ / count);
  }
  return steps;
}

void TranslationFirstTrajectoryGenerator::startNewIteration(
  const nav_2d_msgs::msg::Twist2D & current_velocity)
{
  StandardTrajectoryGenerator::startNewIteration(current_velocity);
  translations_.clear();
  pivots_.clear();
  next_ = 0;
  // 先仿真制动轨迹。标准采样器会排除全零目标，停车时显式加入。
  if (sampling_ == Sampling::Stop) {
    pivots_.emplace_back();
    return;
  }
  // DWB keeps the first candidate on an exact tie. Put translations first
  // while keeping the configured moving turn limit and DWB's collision checks.
  while (StandardTrajectoryGenerator::hasMoreTwists()) {
    const auto twist = StandardTrajectoryGenerator::nextTwist();
    if (twist.x != 0.0 || twist.y != 0.0) {
      // 短机动在狭窄的足迹通道内前进；沿用有效速度样本和实时限速。
      const bool slow_forward = sampling_ == Sampling::ManeuverDrive &&
        twist.x > 0.0 && twist.x <= 0.08 && twist.y == 0.0;
      if ((sampling_ == Sampling::Normal || slow_forward) &&
        std::abs(twist.theta) <= max_moving_yaw_)
      {
        translations_.push_back(twist);
      }
    } else if (sampling_ == Sampling::Normal ||
      (sampling_ == Sampling::LeftPivot && twist.theta > 1e-6) ||
      (sampling_ == Sampling::RightPivot && twist.theta < -1e-6))
    {
      // 对称采样网格的中点可能是约 -1e-15；只有真实角速度能完成精细对正。
      pivots_.push_back(twist);
    }
  }
}

bool TranslationFirstTrajectoryGenerator::hasMoreTwists()
{
  return next_ < translations_.size() + pivots_.size();
}

nav_2d_msgs::msg::Twist2D TranslationFirstTrajectoryGenerator::nextTwist()
{
  const auto index = next_++;
  if (index < translations_.size()) {
    return translations_[index];
  }
  return pivots_[index - translations_.size()];
}

}  // namespace aether_dwb_hot

PLUGINLIB_EXPORT_CLASS(
  aether_dwb_hot::TranslationFirstTrajectoryGenerator, dwb_core::TrajectoryGenerator)
