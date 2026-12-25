#include "aether_velocity_arbiter/node.hpp"

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<aether_velocity_arbiter::ArbiterNode>());
  rclcpp::shutdown();
  return 0;
}
