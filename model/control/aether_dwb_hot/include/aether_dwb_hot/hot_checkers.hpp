#pragma once

#include <atomic>
#include <nav2_controller/plugins/pose_progress_checker.hpp>
#include <nav2_controller/plugins/simple_goal_checker.hpp>

namespace aether_dwb_hot
{
// 同一 controller_server 的控制器和终点检查器共享实际阶段完成状态。
std::shared_ptr<std::atomic_bool> maneuverGate(
  const std::shared_ptr<nav2_costmap_2d::Costmap2DROS> & costmap);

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
  std::shared_ptr<std::atomic_bool> maneuver_gate_;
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
