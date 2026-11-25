#include "zkxs_dwb_hot/translation_first.hpp"

#include <pluginlib/class_list_macros.hpp>

namespace zkxs_dwb_hot
{

// Export both generators from the same library. The upstream implementation is
// also a linked dependency and cannot be loaded again as an independent factory.
class StandardTrajectoryGenerator : public dwb_plugins::StandardTrajectoryGenerator
{
};

void TranslationFirstTrajectoryGenerator::startNewIteration(
  const nav_2d_msgs::msg::Twist2D & current_velocity)
{
  StandardTrajectoryGenerator::startNewIteration(current_velocity);
  translations_.clear();
  pivots_.clear();
  next_ = 0;
  // DWB keeps the first candidate on an exact tie. Put translations first
  // while retaining every sample and all of DWB's scoring and collision checks.
  while (StandardTrajectoryGenerator::hasMoreTwists()) {
    const auto twist = StandardTrajectoryGenerator::nextTwist();
    if (twist.x != 0.0 || twist.y != 0.0) {
      translations_.push_back(twist);
    } else {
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

}  // namespace zkxs_dwb_hot

PLUGINLIB_EXPORT_CLASS(
  zkxs_dwb_hot::TranslationFirstTrajectoryGenerator, dwb_core::TrajectoryGenerator)
PLUGINLIB_EXPORT_CLASS(
  zkxs_dwb_hot::StandardTrajectoryGenerator, dwb_core::TrajectoryGenerator)
