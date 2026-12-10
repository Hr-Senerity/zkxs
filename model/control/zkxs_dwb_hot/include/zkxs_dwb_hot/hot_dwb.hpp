#pragma once

#include <chrono>
#include <atomic>
#include <cstdint>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include <dwb_core/dwb_local_planner.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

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
  void setPlan(const nav_msgs::msg::Path & path) override;
  void reset() override;
  geometry_msgs::msg::TwistStamped computeVelocityCommands(
    const geometry_msgs::msg::PoseStamped & pose, const geometry_msgs::msg::Twist & velocity,
    nav2_core::GoalChecker * goal_checker) override;
  nav_2d_msgs::msg::Twist2DStamped computeVelocityCommands(
    const nav_2d_msgs::msg::Pose2DStamped & pose,
    const nav_2d_msgs::msg::Twist2D & velocity,
    std::shared_ptr<dwb_msgs::msg::LocalPlanEvaluation> & results) override;
  dwb_msgs::msg::TrajectoryScore scoreTrajectory(
    const dwb_msgs::msg::Trajectory2D & trajectory, double best_score = -1) override;

protected:
  void trackCriticScales(const rclcpp_lifecycle::LifecycleNode::SharedPtr & node,
    const std::string & name);
  void applyCriticScales();
  nav_2d_msgs::msg::Path2D transformGlobalPlan(
    const nav_2d_msgs::msg::Pose2DStamped & pose) override;
  dwb_msgs::msg::TrajectoryScore coreScoringAlgorithm(
    const geometry_msgs::msg::Pose2D & pose,
    nav_2d_msgs::msg::Twist2D velocity,
    std::shared_ptr<dwb_msgs::msg::LocalPlanEvaluation> & results) override;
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
  struct TerminalHeading
  {
    double yaw;
    double tolerance;
  };
  void updatePivot(
    const nav_2d_msgs::msg::Pose2DStamped & pose, const nav_2d_msgs::msg::Path2D & plan,
    PivotClock::time_point now = PivotClock::now(),
    std::optional<TerminalHeading> terminal_heading = std::nullopt);
  enum class PhaseKind {Drive, Pivot};
  struct Phase
  {
    PhaseKind kind;
    std::size_t begin;
    std::size_t end;
  };
  static std::vector<Phase> maneuverPhases(const nav_2d_msgs::msg::Path2D & path);
  void acceptManeuver(const nav_2d_msgs::msg::Path2D & path);
  const Phase * selectPhase(const geometry_msgs::msg::Pose2D & robot,
    const nav_2d_msgs::msg::Twist2D & velocity);

private:
  nav_2d_msgs::msg::Path2D maneuver_path_;
  std::vector<Phase> phases_;
  std::size_t phase_index_{0};
  std::shared_ptr<std::atomic_bool> maneuver_gate_;
  nav_2d_msgs::msg::Twist2D measured_velocity_;
  std::optional<geometry_msgs::msg::Pose2D> drive_target_;
  bool phase_stop_{false};
  std::optional<geometry_msgs::msg::Pose2D> pivot_target_;
  double pivot_error_ = 0.0;
  int pivot_direction_ = 0;
  std::optional<PivotClock::time_point> pivot_reverse_since_;
  std::optional<PivotClock::time_point> pivot_sample_at_;
  bool braking_for_pivot_ = false;
  bool terminal_alignment_ = false;
  bool reset_terminal_oscillation_ = false;
  std::optional<geometry_msgs::msg::Pose> goal_tolerances_;
  double trans_stopped_velocity_ = 0.05;
  std::vector<std::string> keys_;
  std::vector<double> scales_;
  std::mutex scales_mutex_;
  ObstacleResume obstacle_resume_;
  std::mutex recovery_scan_mutex_;
  std::optional<RecoveryObservation> recovery_observation_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr recovery_scan_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr validate_;
  rclcpp::node_interfaces::PostSetParametersCallbackHandle::SharedPtr commit_;
};

}  // namespace zkxs_dwb_hot
