#include "aether_dwb_hot/track_body.hpp"

#include <string>
#include <vector>
#include <nav2_util/array_parser.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>

namespace aether_dwb_hot::body
{
Envelope configured(rclcpp_lifecycle::LifecycleNode & node)
{
  // FollowPath and ArcRetreat share controller_server. No fallback geometry.
  rcl_interfaces::msg::ParameterDescriptor descriptor;
  descriptor.read_only = true;
  if (!node.has_parameter("guard_footprint")) {
    node.declare_parameter<std::string>("guard_footprint", "", descriptor);
  }
  if (!node.has_parameter("guard_padding")) {
    node.declare_parameter<double>("guard_padding", -1., descriptor);
  }
  // Use the same nested-array parser as Nav2's makeFootprintFromString.
  std::string error;
  const auto vertices = nav2_util::parseVVF(node.get_parameter("guard_footprint").as_string(), error);
  if (!error.empty() || vertices.size() != 4) {
    throw std::invalid_argument("Expected four Track guard corners in vehicle nav2.yaml");
  }
  struct Corner {float x, y;};
  std::vector<Corner> points;
  for (const auto & xy : vertices) {
    if (xy.size() != 2) {throw std::invalid_argument("Each guard corner needs x and y");}
    points.push_back({xy[0], xy[1]});
  }
  return Envelope::from(points, node.get_parameter("guard_padding").as_double());
}
}  // namespace aether_dwb_hot::body
