#pragma once

#include <cstddef>
#include <vector>

#include <dwb_plugins/standard_traj_generator.hpp>

namespace zkxs_dwb_hot
{

class TranslationFirstTrajectoryGenerator : public dwb_plugins::StandardTrajectoryGenerator
{
public:
  void startNewIteration(const nav_2d_msgs::msg::Twist2D & current_velocity) override;
  bool hasMoreTwists() override;
  nav_2d_msgs::msg::Twist2D nextTwist() override;

private:
  std::vector<nav_2d_msgs::msg::Twist2D> translations_;
  std::vector<nav_2d_msgs::msg::Twist2D> pivots_;
  std::size_t next_ = 0;
};

}  // namespace zkxs_dwb_hot
