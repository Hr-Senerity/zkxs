#include "zkxs_task_executor/node.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<zkxs_task_executor::TaskExecutor>());
  rclcpp::shutdown();
  return 0;
}
