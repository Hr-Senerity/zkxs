#include "pointcloud_filter.hpp"

#include <memory>
#include <stdexcept>
#include <string>

#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <rclcpp/rclcpp.hpp>

namespace date_adapter
{

class PointCloudFilterNode : public rclcpp::Node
{
public:
  PointCloudFilterNode()
  : Node("pointcloud_filter"), filter_(read_options())
  {
    const auto input = setting<std::string>("topics.input_cloud", "/rslidar_points");
    const auto output = setting<std::string>("topics.output_cloud", "/rslidar_points_filtered");
    if (get_node_topics_interface()->resolve_topic_name(input) ==
      get_node_topics_interface()->resolve_topic_name(output))
    {
      throw std::invalid_argument("Point cloud input and output topics must differ");
    }
    const auto qos = rclcpp::SensorDataQoS();
    publisher_ = create_publisher<sensor_msgs::msg::PointCloud2>(output, qos);
    subscription_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      input, qos, [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr cloud) {
        try {
          publisher_->publish(filter_.apply(*cloud));
        } catch (const std::invalid_argument & error) {
          RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "%s", error.what());
        }
      });
  }

private:
  template<typename T>
  T setting(const std::string & name, const T & value)
  {
    rcl_interfaces::msg::ParameterDescriptor descriptor;
    descriptor.read_only = true;
    return declare_parameter<T>(name, value, descriptor);
  }

  PointCloudFilterOptions read_options()
  {
    PointCloudFilterOptions options;
    options.box_enabled = setting("box_filter.enabled", false);
    const auto mode = setting<std::string>("box_filter.mode", "keep_inside");
    if (mode != "keep_inside" && mode != "exclude_inside") {
      throw std::invalid_argument("box_filter.mode must be keep_inside or exclude_inside");
    }
    options.keep_inside = mode == "keep_inside";
    const std::array<std::string, 3> axes{"x", "y", "z"};
    for (std::size_t axis = 0; axis < axes.size(); ++axis) {
      options.box_min[axis] = setting("box_filter.min_" + axes[axis] + "_m", options.box_min[axis]);
      options.box_max[axis] = setting("box_filter.max_" + axes[axis] + "_m", options.box_max[axis]);
    }
    options.voxel_enabled = setting("voxel_filter.enabled", false);
    options.leaf_size_m = setting("voxel_filter.leaf_size_m", options.leaf_size_m);
    return options;
  }

  PointCloudFilter filter_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr publisher_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr subscription_;
};

}  // namespace date_adapter

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  int exit_code = 0;
  try {
    rclcpp::spin(std::make_shared<date_adapter::PointCloudFilterNode>());
  } catch (const std::exception & error) {
    RCLCPP_ERROR(rclcpp::get_logger("pointcloud_filter"), "%s", error.what());
    exit_code = 1;
  }
  rclcpp::shutdown();
  return exit_code;
}
