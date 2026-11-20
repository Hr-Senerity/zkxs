#include "zkxs_mola_grid/mola_grid.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 4);
  const auto node = std::make_shared<zkxs_mola_grid::MolaGrid>();
  executor.add_node(node);
  executor.spin();
  rclcpp::shutdown();
  return 0;
}
