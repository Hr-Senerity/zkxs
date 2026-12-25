// Test-only ROS mono8 to padded limited-range NV12 bridge. Never installed.
#include "aether_nv12_frame/descriptor.hpp"
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sys/mman.h>
#include <unistd.h>
#include <memory>

namespace nv = aether_nv12_frame;
using namespace std::chrono_literals;

int main(int argc, char ** argv)
{
  if (argc != 2) {return 2;}
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("synthetic_nv12_source");
  const nv::Format fmt{"fixture", "synthetic_color_optical_frame", 640, 480, 64, 338048, 704, 768};
  const size_t size = fmt.uv_offset + fmt.uv_pitch * 240;
  std::vector<int> fds;
  std::vector<uint8_t *> planes;
  for (int i = 0; i < 12; ++i) {
    auto fd = memfd_create("synthetic", MFD_CLOEXEC);
    if (fd < 0 || ftruncate(fd, size)) {return 3;}
    auto * memory = static_cast<uint8_t *>(mmap(nullptr, size, PROT_WRITE, MAP_SHARED, fd, 0));
    if (memory == MAP_FAILED) {return 4;}
    std::fill_n(memory + fmt.uv_offset, fmt.uv_pitch * 240, 128);
    planes.push_back(memory);
    fds.push_back(fd);
  }
  // Rebuild once during the active run with fresh allocations and reset source sequence.
  size_t base = 0;
  uint64_t seq = 0;
  auto make_pool = [&] {
    return std::make_unique<nv::Producer>(argv[1], fmt,
      std::vector<int>(fds.begin() + base, fds.begin() + base + 6));
  };
  auto producer = make_pool();
  auto pump = node->create_wall_timer(1ms, [&] {
    producer->service();
    if (!base && producer->stats().released >= 6 && !producer->stats().in_flight) {
      producer.reset();
      base = 6;
      seq = 0;
      producer = make_pool();
    }
  });
  auto qos = rclcpp::SensorDataQoS().keep_last(2);
  auto pub = node->create_publisher<nv::msg::Nv12Frame>(nv::frame_topic, qos);
  using Image = sensor_msgs::msg::Image;
  auto sub = node->create_subscription<Image>(
    "/fixture/nv12_input", qos, [&](Image::ConstSharedPtr image) {
      if (!producer->stats().readers || image->width != fmt.width || image->height != fmt.height ||
        image->step != fmt.width || image->encoding != "mono8" ||
        image->data.size() != fmt.width * fmt.height) {return;}
      const auto slot = producer->reserve();
      if (!slot) {return;}
      auto * y = planes.at(base + *slot) + fmt.y_offset;
      for (uint32_t row = 0; row < fmt.height; ++row) {
        for (uint32_t col = 0; col < fmt.width; ++col) {
          y[row * fmt.y_pitch + col] = 16 + image->data[row * fmt.width + col] * 219 / 255;
        }
      }
      const auto stamp = rclcpp::Time(image->header.stamp).nanoseconds();
      pub->publish(nv::describe(fmt, producer->publish(*slot, ++seq, stamp)));
    });
  rclcpp::spin(node);
  pump->cancel();
  producer.reset();
  for (const auto fd : fds) {close(fd);}
  for (auto * plane : planes) {munmap(plane, size);}
  rclcpp::shutdown();
}
