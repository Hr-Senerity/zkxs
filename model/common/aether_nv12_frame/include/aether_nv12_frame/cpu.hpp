#pragma once
#include "aether_nv12_frame/pool.hpp"
#include <cstddef>
#include <cstdint>

namespace aether_nv12_frame
{
enum class Backend { dma_buf, test_memfd };

// One granted frame. End CPU access explicitly before Reader::release.
// If finish fails, disconnect without returning the lease.
class CpuView final {
public:
  CpuView(int fd, const Format & format, Backend backend = Backend::dma_buf);
  CpuView(const CpuView &) = delete;
  CpuView & operator=(const CpuView &) = delete;
  ~CpuView();
  const uint8_t * y() const;
  const uint8_t * uv() const;
  bool finish();
private:
  int fd_;
  Format format_;
  size_t bytes_;
  Backend backend_;
  void * data_{};
  bool ok_{};
};
}  // namespace aether_nv12_frame
