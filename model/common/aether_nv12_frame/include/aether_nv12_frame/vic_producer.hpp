#pragma once

#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <string>

#include <aether_nv12_frame/pool.hpp>

namespace aether_nv12_frame {

struct VicTimings {
  uint64_t copies{}, bytes{}, copy_us{}, transforms{}, transform_us{}, idle{};
};

// A single writer (the color worker) owns the VIC session and input mapping.
// Recreate on every stream start. No borrowed data survives submit().
class VicProducer final {
 public:
  VicProducer(const std::string &socket, const std::string &camera, const std::string &optical_frame,
              uint32_t width, uint32_t height, uint32_t slots,
              std::function<void(uint32_t)> on_quarantine = {});
  ~VicProducer();
  std::optional<Frame> submit(const void *yuyv, size_t bytes, uint64_t seq,
                              int64_t stamp_ns);
  const Format &format() const;
  Stats stats() const;
  VicTimings timings() const;

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
}  // namespace aether_nv12_frame
