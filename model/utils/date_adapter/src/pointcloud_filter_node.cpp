#include "output_pulse.hpp"
#include "date_adapter/pointcloud_filter.hpp"
#include "date_adapter/cloud_deskew.hpp"

#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>

namespace date_adapter
{
namespace
{

constexpr std::array<const char *, 3> kMinKeys{
  "box_filter.min_x_m", "box_filter.min_y_m", "box_filter.min_z_m"};
constexpr std::array<const char *, 3> kMaxKeys{
  "box_filter.max_x_m", "box_filter.max_y_m", "box_filter.max_z_m"};

bool keep_inside(const std::string & mode)
{
  if (mode != "keep_inside" && mode != "exclude_inside") {
    throw std::invalid_argument("box_filter.mode must be keep_inside or exclude_inside");
  }
  return mode == "keep_inside";
}

}  // namespace

class PointCloudFilterNode : public rclcpp::Node
{
public:
  explicit PointCloudFilterNode(const rclcpp::NodeOptions & options)
  : Node("pointcloud_filter", options), filter_(declare_options())
  {
    rcl_interfaces::msg::ParameterDescriptor startup_only;
    startup_only.read_only = true;
    const auto input = declare_parameter<std::string>(
      "topics.input_cloud", "/lidar/points_raw", startup_only);
    const auto output = declare_parameter<std::string>(
      "topics.output_cloud", "/lidar/points_filtered", startup_only);
    if (get_node_topics_interface()->resolve_topic_name(input) ==
      get_node_topics_interface()->resolve_topic_name(output))
    {
      throw std::invalid_argument("Point cloud input and output topics must differ");
    }
    validate_parameters_ = add_on_set_parameters_callback([this](const auto & changes) {
      rcl_interfaces::msg::SetParametersResult result;
      try {
        proposed_filter(changes);
        result.successful = true;
      } catch (const std::exception & error) {
        result.reason = error.what();
      }
      return result;
    });
    commit_parameters_ = add_post_set_parameters_callback([this](const auto & changes) {
      filter_ = proposed_filter(changes);
    });

    // The standard parameter services and pipeline processing use the default callback group.
    const auto qos = rclcpp::SensorDataQoS();
    auto input_qos = qos;
    const auto input_depth = declare_parameter<int>("topics.input_depth", 5, startup_only);
    if (input_depth < 1 || input_depth > 100) {
      throw std::invalid_argument("topics.input_depth must be in [1, 100]");
    }
    input_qos.keep_last(input_depth);
    publisher_ = create_publisher<sensor_msgs::msg::PointCloud2>(output, qos);
    if (declare_parameter("deskew.enabled", false, startup_only)) {
      deskew_ = std::make_unique<CloudDeskew>(*this, [this](PointCloud2::UniquePtr cloud) {
        return filter_and_publish(std::move(cloud));
      });
      input_qos.keep_last(1);
    }
    subscription_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      input, input_qos, [this](PointCloud2::UniquePtr cloud) {
        if (deskew_) {
          deskew_->enqueue(std::move(cloud));
        } else {
          filter_and_publish(std::move(cloud));
        }
      });
  }

private:
  bool filter_and_publish(PointCloud2::UniquePtr cloud)
  {
    try {
      filter_.apply_in_place(*cloud);
      const auto stamp = cloud->header.stamp;
      const bool empty = cloud->width == 0 || cloud->height == 0 || cloud->data.empty();
      publisher_->publish(std::move(cloud));
      pulse_.sent(stamp, empty);
      return true;
    } catch (const std::invalid_argument & error) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "%s", error.what());
      return false;
    }
  }

  PointCloudFilterOptions declare_options()
  {
    // A raw vehicle YAML has nested profiles, not the six resolved ROS parameters.
    // Never silently use the generic +/-1 m bounds for a vehicle.
    const auto & params = get_node_parameters_interface()->get_parameter_overrides();
    const auto first = params.lower_bound("box_filter.models.");
    if (first != params.end() && first->first.starts_with("box_filter.models.")) {
      for (std::size_t axis = 0; axis < 3; ++axis) {
        if (!params.contains(kMinKeys[axis]) || !params.contains(kMaxKeys[axis])) {
          throw std::invalid_argument(
            "Unresolved box_filter.models: use date_adapter.launch.py or the vehicle launch");
        }
      }
    }
    PointCloudFilterOptions options;
    options.box_enabled = declare_parameter("box_filter.enabled", false);
    options.keep_inside = keep_inside(declare_parameter<std::string>(
      "box_filter.mode", "keep_inside"));
    for (std::size_t axis = 0; axis < kMinKeys.size(); ++axis) {
      options.box_min[axis] = declare_parameter(kMinKeys[axis], options.box_min[axis]);
      options.box_max[axis] = declare_parameter(kMaxKeys[axis], options.box_max[axis]);
    }
    options.voxel_enabled = declare_parameter("voxel_filter.enabled", false);
    options.leaf_size_m = declare_parameter("voxel_filter.leaf_size_m", options.leaf_size_m);
    return options;
  }

  PointCloudFilter proposed_filter(const std::vector<rclcpp::Parameter> & changes) const
  {
    auto options = filter_.options();
    for (const auto & parameter : changes) {
      const auto & name = parameter.get_name();
      if (name == "box_filter.enabled") {
        options.box_enabled = parameter.as_bool();
      } else if (name == "box_filter.mode") {
        options.keep_inside = keep_inside(parameter.as_string());
      } else if (name == "voxel_filter.enabled") {
        options.voxel_enabled = parameter.as_bool();
      } else if (name == "voxel_filter.leaf_size_m") {
        options.leaf_size_m = parameter.as_double();
      } else {
        for (std::size_t axis = 0; axis < kMinKeys.size(); ++axis) {
          if (name == kMinKeys[axis]) {
            options.box_min[axis] = parameter.as_double();
          } else if (name == kMaxKeys[axis]) {
            options.box_max[axis] = parameter.as_double();
          }
        }
      }
    }
    return PointCloudFilter(options);
  }

  PointCloudFilter filter_;
  std::unique_ptr<CloudDeskew> deskew_;
  OnSetParametersCallbackHandle::SharedPtr validate_parameters_;
  PostSetParametersCallbackHandle::SharedPtr commit_parameters_;
  OutputPulse pulse_{*this};
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr publisher_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr subscription_;
};

std::shared_ptr<rclcpp::Node> make_pointcloud_filter_node(const rclcpp::NodeOptions & options)
{
  return std::make_shared<PointCloudFilterNode>(options);
}

}  // namespace date_adapter

RCLCPP_COMPONENTS_REGISTER_NODE(date_adapter::PointCloudFilterNode)
