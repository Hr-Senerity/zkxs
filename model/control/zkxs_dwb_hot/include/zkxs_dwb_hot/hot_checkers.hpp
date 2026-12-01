#pragma once

#include <nav2_controller/plugins/pose_progress_checker.hpp>
#include <nav2_controller/plugins/simple_goal_checker.hpp>

namespace zkxs_dwb_hot
{
class HotGoalChecker final : public nav2_controller::SimpleGoalChecker
{
public:
  void initialize(const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
    const std::string & name,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap) override;
  bool isGoalReached(const geometry_msgs::msg::Pose & query, const geometry_msgs::msg::Pose & goal,
    const geometry_msgs::msg::Twist & velocity) override;
  bool getTolerances(geometry_msgs::msg::Pose & pose, geometry_msgs::msg::Twist & velocity) override;

private:
  void update();
  rclcpp_lifecycle::LifecycleNode::WeakPtr node_;
  std::vector<std::string> keys_;
};

class HotProgressChecker final : public nav2_controller::PoseProgressChecker
{
public:
  void initialize(const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
    const std::string & name) override;
  bool check(geometry_msgs::msg::PoseStamped & pose) override;

private:
  rclcpp_lifecycle::LifecycleNode::WeakPtr node_;
  std::vector<std::string> keys_;
};
}
