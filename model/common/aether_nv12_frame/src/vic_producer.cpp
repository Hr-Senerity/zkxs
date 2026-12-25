#include "aether_nv12_frame/vic_producer.hpp"

#include <nvbufsurface.h>
#include <nvbufsurftransform.h>

#include <atomic>
#include <chrono>
#include <climits>
#include <cstring>
#include <stdexcept>
#include <thread>
#include <vector>

namespace aether_nv12_frame {
namespace {
using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;
using Surface = std::unique_ptr<NvBufSurface, decltype(&NvBufSurfaceDestroy)>;

void check(int status, const char *operation) {
  if (status != 0) {
    throw std::runtime_error(std::string(operation) + " failed, rc=" + std::to_string(status));
  }
}

Surface allocate(uint32_t width, uint32_t height, NvBufSurfaceColorFormat color) {
  NvBufSurfaceCreateParams params{};
  params.width = width;
  params.height = height;
  params.layout = NVBUF_LAYOUT_PITCH;
  params.memType = NVBUF_MEM_SURFACE_ARRAY;
  params.colorFormat = color;
  NvBufSurface *raw = nullptr;
  check(NvBufSurfaceCreate(&raw, 1, &params), "NvBufSurfaceCreate");
  Surface surface(raw, NvBufSurfaceDestroy);
  if (!surface || !surface->surfaceList || surface->memType != NVBUF_MEM_SURFACE_ARRAY) {
    throw std::runtime_error("VIC requires a Jetson surface array");
  }
  const auto &info = surface->surfaceList[0];
  const auto &p = info.planeParams;
  const bool nv12 = color == NVBUF_COLOR_FORMAT_NV12;
  if (info.width != width || info.height != height || info.layout != NVBUF_LAYOUT_PITCH ||
      info.colorFormat != color || info.bufferDesc > INT_MAX || p.num_planes != (nv12 ? 2u : 1u) ||
      p.pitch[0] < (nv12 ? width : 2 * width) || p.psize[0] < uint64_t(p.pitch[0]) * height ||
      (nv12 && (p.pitch[1] < width || p.psize[1] < uint64_t(p.pitch[1]) * (height / 2) ||
                p.offset[1] < p.offset[0] + uint64_t(p.pitch[0]) * height))) {
    throw std::runtime_error("Unexpected VIC surface format/plane geometry");
  }
  surface->numFilled = 1;
  return surface;
}

// R36 peer ABI. Only the receiving process can supply a valid FD (SCM_RIGHTS).
// Rebuild the value rather than sending SDK padding, reserved data or unused planes.
std::vector<uint8_t> mapMetadata(const NvBufSurface *output) {
  NvBufSurfaceMapParams source{};
  check(NvBufSurfaceGetMapParams(output, 0, &source), "NvBufSurfaceGetMapParams");
  if (source.num_planes != 2 || source.layout != NVBUF_LAYOUT_PITCH ||
      source.memType != NVBUF_MEM_SURFACE_ARRAY || source.colorFormat != NVBUF_COLOR_FORMAT_NV12) {
    throw std::runtime_error("Invalid VIC NV12 export metadata");
  }
  NvBufSurfaceMapParams wire;
  std::memset(&wire, 0, sizeof(wire));
  wire.num_planes = source.num_planes;
  wire.gpuId = source.gpuId;
  wire.totalSize = source.totalSize;
  wire.memType = source.memType;
  wire.layout = source.layout;
  wire.scanformat = source.scanformat;
  wire.colorFormat = source.colorFormat;
  wire.chromaSubsampling = source.chromaSubsampling;
  for (uint32_t i = 0; i < source.num_planes; ++i) {
    const auto &from = source.planes[i];
    auto &to = wire.planes[i];
    to.width = from.width;
    to.height = from.height;
    to.pitch = from.pitch;
    to.offset = from.offset;
    to.psize = from.psize;
    to.secondfieldoffset = from.secondfieldoffset;
    to.blockheightlog2 = from.blockheightlog2;
    to.flags = from.flags;
  }
  std::vector<uint8_t> bytes(sizeof(wire));
  std::memcpy(bytes.data(), &wire, sizeof(wire));
  return bytes;
}
}  // namespace

struct VicProducer::Impl {
  Format format;
  Surface input{nullptr, NvBufSurfaceDestroy};
  std::vector<Surface> outputs;
  std::unique_ptr<Producer> pool;
  VicTimings timing{};
  bool mapped{}, configured{}, failed{};
  std::atomic_bool service_failed{};
  std::jthread pump;

  ~Impl() {
    if (pump.joinable()) {
      pump.request_stop();
      pump.join();
    }
    if (mapped) {
      NvBufSurfaceUnMap(input.get(), 0, 0);
    }
  }
};

VicProducer::VicProducer(const std::string &socket, const std::string &camera,
                         const std::string &optical_frame, uint32_t width, uint32_t height,
                         uint32_t slots, std::function<void(uint32_t)> on_quarantine)
    : impl_(std::make_unique<Impl>()) {
  if (!width || !height || width % 2 || height % 2 || width > 8192 || height > 8192 ||
      (slots != 6 && slots != 8)) {
    throw std::invalid_argument("VIC requires even dimensions and 6 or 8 slots");
  }
  auto &s = *impl_;
  s.input = allocate(width, height, NVBUF_COLOR_FORMAT_YUYV);
  check(NvBufSurfaceMap(s.input.get(), 0, 0, NVBUF_MAP_WRITE), "NvBufSurfaceMap YUYV");
  s.mapped = true;
  check(NvBufSurfaceSyncForCpu(s.input.get(), 0, 0), "NvBufSurfaceSyncForCpu YUYV");
  if (!s.input->surfaceList[0].mappedAddr.addr[0]) {
    throw std::runtime_error("VIC input is not CPU mappable");
  }
  std::vector<int> fds;
  std::vector<std::vector<uint8_t>> metadata;
  for (uint32_t i = 0; i < slots; ++i) {
    auto output = allocate(width, height, NVBUF_COLOR_FORMAT_NV12);
    const auto &info = output->surfaceList[0];
    const auto &p = info.planeParams;
    if (i == 0) {
      s.format = {camera, optical_frame, width, height, p.offset[0], p.offset[1],
                  p.pitch[0], p.pitch[1], Matrix::bt601,
                  Range::limited};
    } else if (s.format.y_offset != p.offset[0] || s.format.uv_offset != p.offset[1] ||
               s.format.y_pitch != p.pitch[0] || s.format.uv_pitch != p.pitch[1]) {
      throw std::runtime_error("Inconsistent NV12 pool slot layout");
    }
    fds.push_back(static_cast<int>(info.bufferDesc));
    metadata.push_back(mapMetadata(output.get()));
    s.outputs.push_back(std::move(output));
  }
  s.pool = std::make_unique<Producer>(socket, s.format, fds, 2, 1000, metadata);
  s.pump = std::jthread([&s, on_quarantine](std::stop_token stop) {
    try {
      while (!stop.stop_requested()) {
        // The pool mutex is released before invoking any logger, even at exhaustion.
        const auto quarantined = s.pool->service();
        if (quarantined && on_quarantine) on_quarantine(quarantined);
        std::this_thread::sleep_for(1ms);
      }
    } catch (...) {
      s.service_failed.store(true);
    }
  });
}

VicProducer::~VicProducer() = default;

std::optional<Frame> VicProducer::submit(const void *yuyv, size_t bytes,
                                         uint64_t seq, int64_t stamp_ns) {
  auto &s = *impl_;
  if (s.failed || s.service_failed.load()) {
    throw std::runtime_error("VIC producer fault, stream restart required");
  }
  if (!s.pool->stats().readers) {
    ++s.timing.idle;
    return {};
  }
  const size_t row = 2u * s.format.width;
  const uint32_t height = s.format.height;
  // The producer accepts tightly packed YUYV only. Never guess a padded stride.
  if (!yuyv || bytes != row * height || seq == 0 || stamp_ns <= 0) {
    throw std::invalid_argument("Expected a packed YUYV frame with positive sequence and timestamp");
  }
  if (!s.configured) {
    NvBufSurfTransformConfigParams session{};
    session.compute_mode = NvBufSurfTransformCompute_VIC;
    check(NvBufSurfTransformSetSessionParams(&session), "VIC session");
    s.configured = true;
  }
  const auto slot = s.pool->reserve();
  if (!slot) {
    return {};
  }
  // A failing hardware call must not make its buffers available for a later frame.
  s.failed = true;
  const auto start = Clock::now();
  const auto &src = s.input->surfaceList[0];
  const size_t pitch = src.planeParams.pitch[0];
  auto *dst = static_cast<uint8_t *>(src.mappedAddr.addr[0]);
  if (pitch == row) {
    std::memcpy(dst, yuyv, bytes);
  } else {
    for (uint32_t y = 0; y < height; ++y) {
      std::memcpy(dst + pitch * y, static_cast<const uint8_t *>(yuyv) + row * y, row);
    }
  }
  ++s.timing.copies;
  s.timing.bytes += bytes;
  check(NvBufSurfaceSyncForDevice(s.input.get(), 0, 0), "NvBufSurfaceSyncForDevice");
  const auto copied = Clock::now();
  s.timing.copy_us += std::chrono::duration_cast<std::chrono::microseconds>(copied - start).count();
  NvBufSurfTransformRect rect{0, 0, s.format.width, height};
  NvBufSurfTransformParams params{};
  params.src_rect = &rect;
  params.dst_rect = &rect;
  params.transform_flag = NVBUFSURF_TRANSFORM_FILTER;
  params.transform_filter = NvBufSurfTransformInter_Nearest;
  // Synchronous transform into the exported slot. No output staging or CPU readback.
  check(NvBufSurfTransform(s.input.get(), s.outputs.at(*slot).get(), &params), "VIC YUYV to NV12");
  ++s.timing.transforms;
  s.timing.transform_us += std::chrono::duration_cast<std::chrono::microseconds>(Clock::now() - copied).count();
  auto frame = s.pool->publish(*slot, seq, stamp_ns);
  s.failed = false;
  return frame;
}

const Format &VicProducer::format() const { return impl_->format; }
Stats VicProducer::stats() const { return impl_->pool->stats(); }
VicTimings VicProducer::timings() const { return impl_->timing; }
}  // namespace aether_nv12_frame
