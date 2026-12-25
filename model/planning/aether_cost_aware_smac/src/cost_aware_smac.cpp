#include <cmath>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <utility>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav2_smac_planner/smac_planner_2d.hpp>
#include <nav2_util/geometry_utils.hpp>
#include <pluginlib/class_list_macros.hpp>

#include "aether_cost_aware_smac/path_cost.hpp"

namespace aether_cost_aware_smac
{

class CostAwareSmac2D : public nav2_smac_planner::SmacPlanner2D
{
public:
  void configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
    std::string name, std::shared_ptr<tf2_ros::Buffer> tf,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap) override
  {
    SmacPlanner2D::configure(parent, name, std::move(tf), std::move(costmap));
    nav2_smac_planner::SmootherParams settings;
    settings.get(parent.lock(), name);
    settings.holonomic_ = true;
    // Jazzy refinement recursively spends the supplied duration again.
    settings.do_refinement_ = false;
    candidate_smoother_ = std::make_unique<nav2_smac_planner::Smoother>(settings);
    candidate_smoother_->initialize(1e-50);  // Holonomic 2D planning has no turning radius.
    settings.max_its_ = 0;
    // Jazzy's official planner skips smoothing when max_iterations is zero.
    _smoother = std::make_unique<nav2_smac_planner::Smoother>(settings);
  }

  void cleanup() override
  {
    candidate_smoother_.reset();
    SmacPlanner2D::cleanup();
  }

  nav_msgs::msg::Path createPlan(
    const geometry_msgs::msg::PoseStamped & start,
    const geometry_msgs::msg::PoseStamped & goal,
    std::function<bool()> cancelled) override
  {
    std::lock_guard<std::mutex> planning_lock(plan_mutex_);
    checkCancellation(cancelled);
    const auto start_time = Clock::now();
    auto raw = SmacPlanner2D::createPlan(start, goal, [&] {return cancelled && cancelled();});
    checkCancellation(cancelled);
    if (raw.poses.size() <= 11) {
      return raw;
    }

    double time_limit, weight;
    bool allow_unknown, final_approach;
    {
      std::lock_guard<std::mutex> parameter_lock(_mutex);
      time_limit = _max_planning_time;
      weight = _search_info.cost_penalty;
      allow_unknown = _allow_unknown;
      final_approach = _use_final_approach_orientation;
    }
    const Deadline deadline = start_time + std::chrono::duration<double>(time_limit);
    const double remaining = (deadline - Clock::now()).count();
    if (!std::isfinite(remaining) || remaining <= 0.0 ||
      !std::isfinite(weight) || weight < 0.0)
    {
      return raw;
    }

    auto candidate = raw;
    // Validate the finished proposal against one costmap snapshot, outside the live map lock.
    // Passing no grid also avoids Jazzy smoother queries before bounds checking.
    const bool converged = candidate_smoother_->smooth(candidate, nullptr, remaining);
    checkCancellation(cancelled);
    if (!converged || Clock::now() >= deadline) {
      return raw;
    }

    std::optional<nav2_costmap_2d::Costmap2D> snapshot;
    {
      std::lock_guard<nav2_costmap_2d::Costmap2D::mutex_t> map_lock(*_costmap->getMutex());
      if (Clock::now() >= deadline) {
        return raw;
      }
      snapshot.emplace(*_costmap);
    }
    const bool accepted = acceptsSmoothing(
      raw, candidate, *snapshot, weight, allow_unknown, deadline, cancelled);
    checkCancellation(cancelled);
    if (!accepted || Clock::now() >= deadline) {
      RCLCPP_DEBUG(_logger, "Retaining raw Smac 2D path after smoothing evaluation");
      return raw;
    }

    auto & terminal = candidate.poses.back().pose;
    if (final_approach) {
      const auto & previous = candidate.poses[candidate.poses.size() - 2].pose.position;
      terminal.orientation = nav2_util::geometry_utils::orientationAroundZAxis(
        std::atan2(terminal.position.y - previous.y, terminal.position.x - previous.x));
    } else {
      terminal.orientation = raw.poses.back().pose.orientation;
    }
    return candidate;
  }

private:
  std::mutex plan_mutex_;
  std::unique_ptr<nav2_smac_planner::Smoother> candidate_smoother_;
};

}  // namespace aether_cost_aware_smac

PLUGINLIB_EXPORT_CLASS(aether_cost_aware_smac::CostAwareSmac2D, nav2_core::GlobalPlanner)
