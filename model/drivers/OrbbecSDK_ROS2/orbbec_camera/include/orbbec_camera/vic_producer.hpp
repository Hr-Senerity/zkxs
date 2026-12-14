#pragma once

#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>

#include <zkxs_nv12_frame/pool.hpp>

namespace orbbec_camera {

struct VicTimings {
  uint64_t copies{}, bytes{}, copy_us{}, transform_us{}, idle{};
};

// A single writer (the color worker) owns the VIC session and SDK input mapping.
// Recreate on every stream start. No borrowed SDK data survives submit().
class VicProducer final {
 public:
  VicProducer(const std::string &socket, const std::string &camera, const std::string &optical_frame,
              uint32_t width, uint32_t height, uint32_t slots);
  ~VicProducer();
  std::optional<zkxs_nv12_frame::Frame> submit(const void *yuyv, size_t bytes, uint64_t seq,
                                               int64_t stamp_ns);
  const zkxs_nv12_frame::Format &format() const;
  zkxs_nv12_frame::Stats stats() const;
  VicTimings timings() const;

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
}  // namespace orbbec_camera
