#include "orbbec_camera/nv12_publisher.hpp"
#include "orbbec_camera/vic_producer.hpp"

#include <rclcpp/rclcpp.hpp>
#include <zkxs_nv12_frame/descriptor.hpp>

namespace orbbec_camera {
using Notice = zkxs_nv12_frame::msg::Nv12Frame;

struct Nv12Publisher::Impl {
  VicProducer vic;
  rclcpp::Publisher<Notice>::SharedPtr publisher;
  uint64_t last_seq{};
};

Nv12Publisher::Nv12Publisher(rclcpp::Node &node, const std::string &socket,
                             const std::string &camera, const std::string &optical_frame,
                             uint32_t width, uint32_t height, uint32_t slots)
    : impl_(new Impl{VicProducer(socket, camera, optical_frame, width, height, slots),
                     node.create_publisher<Notice>("color/nv12/frame",
                                                   rclcpp::SensorDataQoS().keep_last(2))}) {
  const auto &f = impl_->vic.format();
  RCLCPP_INFO_STREAM(node.get_logger(), "VIC YUYV -> NV12 " << width << "x" << height
                     << " pitch=" << f.y_pitch << "," << f.uv_pitch << " offset=" << f.y_offset
                     << "," << f.uv_offset << " slots=" << slots << " socket=" << socket);
}

Nv12Publisher::~Nv12Publisher() = default;

void Nv12Publisher::publish(const void *data, size_t bytes, uint32_t width, uint32_t height,
                            uint64_t index, int64_t stamp_ns) {
  const auto &format = impl_->vic.format();
  if (width != format.width || height != format.height || index <= impl_->last_seq) {
    throw std::runtime_error("unexpected YUYV geometry or non-increasing source index");
  }
  const auto frame = impl_->vic.submit(data, bytes, index, stamp_ns);
  if (!frame) return;
  impl_->last_seq = frame->seq;
  impl_->publisher->publish(zkxs_nv12_frame::describe(format, *frame));
}

uint32_t Nv12Publisher::readers() const { return impl_->vic.stats().readers; }
}  // namespace orbbec_camera
