#pragma once

#include <memory>
#include <mutex>
#include <optional>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>

namespace aether_dwb_hot
{
// Only the checked ArcRetreat return path can issue a single-use reverse sample.
struct ArcSample
{
  std::mutex mutex;
  std::optional<geometry_msgs::msg::TwistStamped> checked;
};
std::shared_ptr<ArcSample> arcSample(const rclcpp_lifecycle::LifecycleNode::SharedPtr & node);

class NavigationOutput
{
public:
  static std::shared_ptr<NavigationOutput> configure(
    const rclcpp_lifecycle::LifecycleNode::SharedPtr & node, bool allow_arc);
  virtual void activate() = 0;
  virtual void deactivate() = 0;
  virtual ~NavigationOutput() = default;
};
}
