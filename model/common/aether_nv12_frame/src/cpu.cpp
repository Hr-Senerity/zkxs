#include "aether_nv12_frame/cpu.hpp"
#include <cerrno>
#include <linux/dma-buf.h>
#include <stdexcept>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <system_error>

namespace aether_nv12_frame
{
namespace
{
bool sync_read(int fd, uint64_t flags)
{
  dma_buf_sync sync{flags | DMA_BUF_SYNC_READ};
  for (int attempt = 0; attempt < 16; ++attempt) {
    if (ioctl(fd, DMA_BUF_IOCTL_SYNC, &sync) == 0) {return true;}
    if (errno != EAGAIN && errno != EINTR) {break;}
  }
  return false;
}
}

CpuView::CpuView(int fd, const Format & f, Backend backend)
: fd_(fd), format_(f), bytes_(uint64_t(f.uv_offset) + uint64_t(f.uv_pitch) * (f.height / 2)),
  backend_(backend)
{
  struct stat st{};
  if (!f.width || !f.height || f.width % 2 || f.height % 2 ||
    f.y_pitch < f.width || f.uv_pitch < f.width ||
    uint64_t(f.y_offset) + uint64_t(f.y_pitch) * f.height > f.uv_offset ||
    bytes_ > UINT32_MAX || fstat(fd, &st) || st.st_size < int64_t(bytes_))
  {
    throw std::invalid_argument("invalid linear NV12 bounds");
  }
  data_ = mmap(nullptr, bytes_, PROT_READ, MAP_SHARED, fd, 0);
  if (data_ == MAP_FAILED) {throw std::system_error(errno, std::generic_category(), "NV12 mmap");}
  if (backend_ != Backend::test_memfd && !sync_read(fd_, DMA_BUF_SYNC_START)) {
    const int error = errno;
    munmap(data_, bytes_);
    throw std::system_error(error, std::generic_category(), "DMA_BUF_SYNC_START");
  }
}

CpuView::~CpuView() {finish();}
const uint8_t * CpuView::y() const
{
  return data_ ? static_cast<const uint8_t *>(data_) + format_.y_offset : nullptr;
}
const uint8_t * CpuView::uv() const
{
  return data_ ? static_cast<const uint8_t *>(data_) + format_.uv_offset : nullptr;
}

bool CpuView::finish()
{
  if (data_) {
    ok_ = backend_ == Backend::test_memfd || sync_read(fd_, DMA_BUF_SYNC_END);
    if (munmap(data_, bytes_)) {ok_ = false;}
    data_ = nullptr;
  }
  return ok_;
}
}  // namespace aether_nv12_frame
