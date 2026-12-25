#include <tf2/utils.h>

#include <nav2_mppi_controller/critics/obstacles_critic.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include "aether_cost_aware_smac/retreat_window.hpp"

namespace mppi::critics {
class RetreatCritic final : public ObstaclesCritic {
 public:
  void score(CriticData& data) override {
    using namespace aether_cost_aware_smac::retreat;
    const auto& pose = data.state.pose.pose;
    Point start{pose.position.x, pose.position.y, tf2::getYaw(pose.orientation)};
    const auto footprint = costmap_ros_->getRobotFootprint();
    std::unique_lock lock(*costmap_->getMutex());
    Window window(*costmap_, start, footprint);
    if (!window.engaged() || parent_name_ != "ArcRetreat") {
      ObstaclesCritic::score(data);
      return;
    }
    const auto& t = data.trajectories;
    bool any = false;
    for (size_t i = 0; i < data.costs.size(); ++i) {
      double support = 0.;
      bool valid = window.advance(start, support);
      for (size_t j = 0; valid && j < t.x.shape(1); ++j) {
        valid = window.advance(Point{t.x(i, j), t.y(i, j), t.yaws(i, j)}, support);
      }
      if (!valid)
        data.costs(i) += collision_cost_;
      else
        any = true;
    }
    data.fail_flag |= !any;
  }
};
}  // namespace mppi::critics
PLUGINLIB_EXPORT_CLASS(mppi::critics::RetreatCritic, mppi::critics::CriticFunction)
