#pragma once

#include <cstddef>
#include <vector>

#include <dwb_plugins/standard_traj_generator.hpp>

namespace aether_dwb_hot
{

class TranslationFirstTrajectoryGenerator : public dwb_plugins::StandardTrajectoryGenerator
{
public:
  enum class Sampling {Normal, ManeuverDrive, Stop, LeftPivot, RightPivot};

  void initialize(
    const nav2_util::LifecycleNode::SharedPtr & node,
    const std::string & plugin_name) override;
  void setSampling(Sampling sampling) {sampling_ = sampling;}
  void startNewIteration(const nav_2d_msgs::msg::Twist2D & current_velocity) override;
  bool hasMoreTwists() override;
  nav_2d_msgs::msg::Twist2D nextTwist() override;

protected:
  std::vector<double> getTimeSteps(const nav_2d_msgs::msg::Twist2D & cmd_vel) override;

private:
  double max_moving_yaw_;
  Sampling sampling_ = Sampling::Normal;
  std::vector<nav_2d_msgs::msg::Twist2D> translations_;
  std::vector<nav_2d_msgs::msg::Twist2D> pivots_;
  std::size_t next_ = 0;
};

}  // namespace aether_dwb_hot
