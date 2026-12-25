#include "aether_task_executor/node.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto executor = std::make_shared<aether_task_executor::TaskExecutor>();
  executor->configure_maps();
  executor->configure_teleop();
  executor->configure_vision();
  executor->configure_follow_path();
  executor->configure_fleet_follow();
  executor->configure_program();
  rclcpp::spin(executor);
  rclcpp::shutdown();
  return 0;
}
