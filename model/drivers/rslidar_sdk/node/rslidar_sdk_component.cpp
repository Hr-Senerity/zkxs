#include "manager/node_manager.hpp"

#include <stdexcept>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>

namespace robosense::lidar
{

class RslidarSdkComponent : public rclcpp::Node
{
public:
  explicit RslidarSdkComponent(const rclcpp::NodeOptions& options)
    : Node("rslidar_sdk", options)
  {
    const auto config_path = declare_parameter<std::string>("config_path", "");
    if (config_path.empty())
    {
      throw std::invalid_argument("Set config_path to an Airy configuration for this vehicle");
    }
    const auto point_cloud_topic = declare_parameter<std::string>("point_cloud_topic", "");
    auto config = YAML::LoadFile(config_path);
    const auto common = config["common"];
    auto lidars = config["lidar"];
    if (!common.IsMap() || !lidars.IsSequence() || lidars.size() == 0)
    {
      throw std::invalid_argument("Expected common settings and at least one lidar in " + config_path);
    }
    const int source = common["msg_source"].as<int>(0);
    if (source != MSG_FROM_LIDAR && source != MSG_FROM_PCAP)
    {
      throw std::invalid_argument("The component expects live LiDAR or PCAP input");
    }
    if (!common["send_point_cloud_ros"].as<bool>(false))
    {
      throw std::invalid_argument("Enable send_point_cloud_ros for the point cloud pipeline");
    }
    if (common["send_packet_ros"].as<bool>(false))
    {
      throw std::invalid_argument("Set send_packet_ros to false for the component. Use the standalone SDK for ROS packet publishing.");
    }
    for (const auto& lidar : lidars)
    {
      if (!lidar["driver"].IsMap() || !lidar["ros"].IsMap())
      {
        throw std::invalid_argument("Each lidar requires driver and ros settings");
      }
    }

    if (!point_cloud_topic.empty())
    {
      if (lidars.size() != 1)
      {
        throw std::invalid_argument("The composed point cloud pipeline requires exactly one lidar");
      }
      lidars[0]["ros"]["ros_send_point_cloud_topic"] = point_cloud_topic;
    }

    manager_.init(config, this);
    manager_.start();
    RCLCPP_INFO(get_logger(), "RSLidar running with configuration %s", config_path.c_str());
  }

private:
  NodeManager manager_;
};

}  // namespace robosense::lidar

RCLCPP_COMPONENTS_REGISTER_NODE(robosense::lidar::RslidarSdkComponent)
