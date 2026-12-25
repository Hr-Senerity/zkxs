#pragma once

#include "aether_dwb_hot/navigation_output.hpp"
#include <chrono>
#include <cstdint>
#include <mutex>
#include <optional>
#include <string>
#include <nav_2d_msgs/msg/twist2_d.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

namespace aether_dwb_hot
{
// Both controllers require fresh stationary scans before resuming after a collision stop.
class ControllerGuard
{
protected:
  using PivotClock = std::chrono::steady_clock;
  struct RecoveryObservation
  {
    std::int64_t stamp_ns;
    PivotClock::time_point received;
  };
  class ObstacleResume
  {
  public:
    void block(PivotClock::time_point now);
    bool blocked() const {return blocked_at_.has_value();}
    bool scanTimedOut(
      const std::optional<RecoveryObservation> & observation, PivotClock::time_point now,
      std::int64_t ros_now_ns) const;
    bool ready(
      const nav_2d_msgs::msg::Twist2D & command, const nav_2d_msgs::msg::Twist2D & measured,
      const std::optional<RecoveryObservation> & observation, PivotClock::time_point now,
      std::int64_t ros_now_ns);

  private:
    static bool fresh(
      const RecoveryObservation & observation, PivotClock::time_point now,
      std::int64_t ros_now_ns);
    struct Confirmation
    {
      int linear;
      int turn;
      PivotClock::time_point began;
      std::int64_t first_stamp_ns;
      std::int64_t latest_stamp_ns;
    };
    std::optional<PivotClock::time_point> blocked_at_;
    PivotClock::time_point last_invalid_;
    std::optional<Confirmation> confirmation_;
  };

  void configureGuard(const rclcpp_lifecycle::LifecycleNode::SharedPtr & node,
    const std::string & name, bool allow_arc = false);
  void activateGuard() {if (output_) {output_->activate();}}
  void deactivateGuard() {if (output_) {output_->deactivate();}}
  void cleanupGuard();
  void resetGuard() {obstacle_resume_ = ObstacleResume{};}
  void blocked() {if (recovery_scan_) {obstacle_resume_.block(PivotClock::now());}}
  void checkScan();
  void checkResume(const nav_2d_msgs::msg::Twist2D & command,
    const nav_2d_msgs::msg::Twist2D & velocity);

private:
  std::shared_ptr<NavigationOutput> output_;
  rclcpp::Clock::SharedPtr guard_clock_;
  std::optional<RecoveryObservation> observation_;
  ObstacleResume obstacle_resume_;
  std::mutex recovery_scan_mutex_;
  std::optional<RecoveryObservation> recovery_observation_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr recovery_scan_;
};
}
