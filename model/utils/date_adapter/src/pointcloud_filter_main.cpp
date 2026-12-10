#include <exception>
#include <memory>

#include <rclcpp/rclcpp.hpp>

namespace date_adapter
{
std::shared_ptr<rclcpp::Node> make_pointcloud_filter_node(const rclcpp::NodeOptions & options);
}

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  int exit_code = 0;
  try {
    rclcpp::spin(date_adapter::make_pointcloud_filter_node(rclcpp::NodeOptions{}));
  } catch (const std::exception & error) {
    RCLCPP_ERROR(rclcpp::get_logger("pointcloud_filter"), "%s", error.what());
    exit_code = 1;
  }
  rclcpp::shutdown();
  return exit_code;
}
