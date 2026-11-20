#pragma once

#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include <dwb_core/dwb_local_planner.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>

namespace zkxs_dwb_hot
{

class HotDwbLocalPlanner : public dwb_core::DWBLocalPlanner
{
public:
  using DWBLocalPlanner::computeVelocityCommands;

  void configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent, std::string name,
    std::shared_ptr<tf2_ros::Buffer> tf,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap) override;
  void cleanup() override;
  nav_2d_msgs::msg::Twist2DStamped computeVelocityCommands(
    const nav_2d_msgs::msg::Pose2DStamped & pose,
    const nav_2d_msgs::msg::Twist2D & velocity,
    std::shared_ptr<dwb_msgs::msg::LocalPlanEvaluation> & results) override;

protected:
  void trackCriticScales(const rclcpp_lifecycle::LifecycleNode::SharedPtr & node,
    const std::string & name);
  void applyCriticScales();

private:
  std::vector<std::string> keys_;
  std::vector<double> scales_;
  std::mutex scales_mutex_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr validate_;
  rclcpp::node_interfaces::PostSetParametersCallbackHandle::SharedPtr commit_;
};

}  // namespace zkxs_dwb_hot
