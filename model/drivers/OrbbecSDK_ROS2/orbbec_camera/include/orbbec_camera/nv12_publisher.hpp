#pragma once

#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>

namespace rclcpp {
class Node;
}

namespace orbbec_camera {
// Keep the upstream ROS driver independent of Jetson headers and the C++20 pool ABI.
class Nv12Publisher final {
 public:
  Nv12Publisher(rclcpp::Node &node, const std::string &socket, const std::string &camera,
                const std::string &optical_frame, uint32_t width, uint32_t height, uint32_t slots);
  ~Nv12Publisher();
  void publish(const void *data, size_t bytes, uint32_t width, uint32_t height, uint64_t index,
               int64_t stamp_ns);
  uint32_t readers() const;

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
}  // namespace orbbec_camera
