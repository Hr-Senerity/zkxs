#pragma once

#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace aether_nv12_frame
{
// Linux, single DMA-BUF per slot, two NV12 planes. Offsets and pitches in bytes.
enum class Matrix : uint32_t { bt601 = 1, bt709 = 2 };
enum class Range : uint32_t { limited = 1, full = 2 };
struct Format {
  std::string camera_id, optical_frame;
  uint32_t width{}, height{}, y_offset{}, uv_offset{}, y_pitch{}, uv_pitch{};
  Matrix matrix{Matrix::bt601};
  Range range{Range::limited};
};
struct Frame {
  uint64_t generation{}, seq{};
  int64_t stamp_ns{};  // Original ROS capture timestamp.
  uint32_t slot{};
  bool operator==(const Frame &) const = default;
};
struct Stats {
  uint64_t published{}, full{}, skipped{}, released{}, quarantined{}, disconnected{}, rejected{};
  uint32_t readers{}, in_flight{};
};

class Producer final {
public:
  // Borrows descriptors during construction, then owns duplicates. One producer per socket.
  Producer(const std::string & path, const Format & format, const std::vector<int> & fds,
    uint32_t max_in_flight = 2, int timeout_ms = 1000,
    const std::vector<std::vector<uint8_t>> & metadata = {});
  ~Producer();
  // Nonblocking. Pump even when idle, e.g. every 1-5 ms. Returns the new total
  // quarantined only on an increase in this round, otherwise zero.
  uint32_t service();
  std::optional<uint32_t> reserve();
  Frame publish(uint32_t slot, uint64_t seq, int64_t stamp_ns);  // after VIC completion
  void cancel(uint32_t slot);  // only if writer idle
  Stats stats() const;
  uint64_t generation() const;
private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

class Reader final {
public:
  Reader();
  ~Reader();
  bool connect(const std::string & path, int timeout_ms = 500);
  void disconnect();
  const Format & format() const;
  uint64_t generation() const;
  int fd(uint32_t slot) const;  // borrowed until disconnect, never close or enqueue after release
  uint32_t slots() const;
  // Opaque import data (<= 2048 bytes per slot), never process-local pointers or FD numbers.
  const std::vector<uint8_t> & metadata(uint32_t slot) const;
  // DDS callback supplies exact frame. Empty request polls latest for standalone probes.
  std::optional<Frame> acquire(std::optional<Frame> requested = {}, int timeout_ms = 100);
  bool holds(const Frame & frame) const;
  bool release(const Frame & frame);  // only after CPU END, CUDA completion or NVENC DQBUF
  bool connected() const;
private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
}  // namespace aether_nv12_frame
