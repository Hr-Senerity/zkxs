#include "orbbec_camera/nv12_publisher.hpp"
#include <aether_nv12_frame/vic_producer.hpp>

#include <rclcpp/rclcpp.hpp>
#include <aether_nv12_frame/descriptor.hpp>

namespace orbbec_camera {
using aether_nv12_frame::VicProducer;
using Notice = aether_nv12_frame::msg::Nv12Frame;

struct Nv12Publisher::Impl {
  VicProducer vic;
  rclcpp::Publisher<Notice>::SharedPtr publisher;
  rclcpp::Logger logger;
  uint64_t last_seq{};
};

Nv12Publisher::Nv12Publisher(rclcpp::Node &node, const std::string &socket,
                             const std::string &camera, const std::string &optical_frame,
                             uint32_t width, uint32_t height, uint32_t slots)
    : impl_(new Impl{VicProducer(socket, camera, optical_frame, width, height, slots,
                         [logger = node.get_logger(), slots](uint32_t quarantined) {
                           if (quarantined == slots) {
                             RCLCPP_ERROR(logger, "NV12 pool exhausted: quarantined=%u total=%u remaining=0",
                                          quarantined, slots);
                           } else {
                             RCLCPP_WARN(logger, "NV12 pool degraded: quarantined=%u total=%u remaining=%u",
                                         quarantined, slots, slots - quarantined);
                           }
                         }),
                     node.create_publisher<Notice>("color/nv12/frame",
                                                   rclcpp::SensorDataQoS().keep_last(2)),
                     node.get_logger()}) {
  const auto &f = impl_->vic.format();
  RCLCPP_INFO_STREAM(node.get_logger(), "VIC YUYV -> NV12 " << width << "x" << height
                     << " pitch=" << f.y_pitch << "," << f.uv_pitch << " offset=" << f.y_offset
                     << "," << f.uv_offset << " slots=" << slots << " socket=" << socket);
}

Nv12Publisher::~Nv12Publisher() {
  // The color worker has stopped. A publication can have zero or many readers.
  const auto t = impl_->vic.timings();
  const auto s = impl_->vic.stats();
  RCLCPP_INFO_STREAM(impl_->logger, "NV12 stream end idle=" << t.idle
                     << " copies=" << t.copies << " bytes=" << t.bytes << " copy_us=" << t.copy_us
                     << " transforms=" << t.transforms << " transform_us=" << t.transform_us
                     << " published=" << s.published << " released=" << s.released
                     << " in_flight=" << s.in_flight << " full=" << s.full
                     << " quarantined=" << s.quarantined);
}

void Nv12Publisher::publish(const void *data, size_t bytes, uint32_t width, uint32_t height,
                            uint64_t index, int64_t stamp_ns) {
  const auto &format = impl_->vic.format();
  if (width != format.width || height != format.height || index <= impl_->last_seq) {
    throw std::runtime_error("unexpected YUYV geometry or non-increasing source index");
  }
  const auto frame = impl_->vic.submit(data, bytes, index, stamp_ns);
  if (!frame) return;
  impl_->last_seq = frame->seq;
  impl_->publisher->publish(aether_nv12_frame::describe(format, *frame));
}

uint32_t Nv12Publisher::readers() const { return impl_->vic.stats().readers; }
}  // namespace orbbec_camera
