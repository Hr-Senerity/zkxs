// Local integration fixture only. The installed executable always requires DMA-BUF sync.
#include "zkxs_vision_control/vision_node.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<zkxs_vision_control::VisionNode>(
    zkxs_nv12_frame::Backend::test_memfd));
  rclcpp::shutdown();
}
