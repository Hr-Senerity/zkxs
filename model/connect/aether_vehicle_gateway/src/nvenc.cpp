#include "aether_vehicle_gateway/nvenc.hpp"

#include <algorithm>
#include <array>
#include <cerrno>
#include <chrono>
#include <cstring>
#include <dlfcn.h>
#include <fcntl.h>
#include <linux/videodev2.h>
#include <nvbufsurface.h>
#include <stdexcept>
#include <string_view>
#include <sys/mman.h>
#include <sys/stat.h>
#include <system_error>
#include <thread>
#include <unistd.h>
#include <v4l2_nv_extensions.h>

namespace aether_vehicle_gateway
{
namespace
{
using Clock = std::chrono::steady_clock;
constexpr auto raw = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
constexpr auto compressed = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;

[[noreturn]] void fail(const char * operation)
{
  throw std::system_error(errno, std::generic_category(), operation);
}

// Passing an FD over SCM_RIGHTS alone does not populate the process-local
// Jetson surface registry. Import each slot once for this pool generation.
struct Imports
{
  void * library{};
  decltype(&NvBufSurfaceImport) import_surface{};
  decltype(&NvBufSurfaceDestroy) destroy{};
  std::vector<NvBufSurface *> surfaces;

  void load(aether_nv12_frame::Reader & reader)
  {
    library = dlopen("libnvbufsurface.so", RTLD_NOW | RTLD_LOCAL);
    if (!library) {throw std::runtime_error(dlerror());}
    import_surface = reinterpret_cast<decltype(import_surface)>(
      dlsym(library, "NvBufSurfaceImport"));
    destroy = reinterpret_cast<decltype(destroy)>(dlsym(library, "NvBufSurfaceDestroy"));
    if (!import_surface || !destroy) {throw std::runtime_error("invalid libnvbufsurface ABI");}
    surfaces.resize(reader.slots());
    const auto & f = reader.format();
    const bool full = f.range == aether_nv12_frame::Range::full;
    const auto color = f.matrix == aether_nv12_frame::Matrix::bt601 ?
      (full ? NVBUF_COLOR_FORMAT_NV12_ER : NVBUF_COLOR_FORMAT_NV12) :
      (full ? NVBUF_COLOR_FORMAT_NV12_709_ER : NVBUF_COLOR_FORMAT_NV12_709);
    for (uint32_t i = 0; i < surfaces.size(); ++i) {
      const auto & bytes = reader.metadata(i);
      NvBufSurfaceMapParams p{};
      if (bytes.size() != sizeof(p)) {throw std::runtime_error("NVENC map metadata size");}
      std::memcpy(&p, bytes.data(), sizeof(p));
      const auto & y = p.planes[0];
      const auto & uv = p.planes[1];
      struct stat original{}, imported{};
      const int fd = reader.fd(i);
      if (fstat(fd, &original)) {fail("NVENC input fstat");}
      if (p.num_planes != 2 || p.layout != NVBUF_LAYOUT_PITCH ||
        p.memType != NVBUF_MEM_SURFACE_ARRAY || p.colorFormat != color ||
        y.width != f.width || y.height != f.height || uv.width != f.width / 2 ||
        uv.height != f.height / 2 || y.pitch != f.y_pitch || uv.pitch != f.uv_pitch ||
        y.offset != f.y_offset || uv.offset != f.uv_offset ||
        uint64_t(y.pitch) * y.height > y.psize || uint64_t(uv.pitch) * uv.height > uv.psize ||
        uint64_t(y.offset) + y.psize > uv.offset ||
        uint64_t(uv.offset) + uv.psize > p.totalSize || p.totalSize > original.st_size)
      {
        throw std::runtime_error("NVENC map metadata mismatch: planes=" +
          std::to_string(p.num_planes) + " layout=" + std::to_string(p.layout) +
          " mem=" + std::to_string(p.memType) + " color=" + std::to_string(p.colorFormat) +
          " y=" + std::to_string(y.width) + "x" + std::to_string(y.height) +
          "/" + std::to_string(y.psize) + " uv=" + std::to_string(uv.width) +
          "x" + std::to_string(uv.height) + "/" + std::to_string(uv.psize) +
          " size=" + std::to_string(p.totalSize) + "/" + std::to_string(original.st_size));
      }
      const int copy = fcntl(fd, F_DUPFD_CLOEXEC, 3);
      if (copy < 0) {fail("NVENC dup");}
      p.fd = copy;
      auto & surface = surfaces[i];
      if (import_surface(&surface, &p) || !surface) {
        ::close(copy);
        throw std::runtime_error("NVENC NvBufSurfaceImport failed");
      }
      if (!surface->surfaceList || !surface->batchSize) {
        ::close(copy);
        throw std::runtime_error("NVENC empty surface");
      }
      const auto descriptor = surface->surfaceList[0].bufferDesc;
      // The imported surface owns its descriptor until NvBufSurfaceDestroy.
      if (descriptor != p.fd) {::close(copy);}
      if (descriptor > INT32_MAX || fstat(static_cast<int>(descriptor), &imported) ||
        original.st_dev != imported.st_dev || original.st_ino != imported.st_ino)
      {
        throw std::runtime_error("NVENC DMA-BUF identity mismatch");
      }
    }
  }

  ~Imports()
  {
    for (auto * surface : surfaces) {
      if (surface) {destroy(surface);}
    }
    if (library) {dlclose(library);}
  }
};

// Runtime binding keeps unrelated gateway features available without NVENC.
struct Driver
{
  void * library{};
  int (*open)(const char *, int, ...){};
  int (*close)(int){};
  int (*ioctl)(int, unsigned long, ...){};
  int fd{-1};

  void start()
  {
    library = dlopen("libnvv4l2.so", RTLD_NOW | RTLD_LOCAL);
    if (!library) {throw std::runtime_error(dlerror());}
    open = reinterpret_cast<decltype(open)>(dlsym(library, "v4l2_open"));
    close = reinterpret_cast<decltype(close)>(dlsym(library, "v4l2_close"));
    ioctl = reinterpret_cast<decltype(ioctl)>(dlsym(library, "v4l2_ioctl"));
    if (!open || !close || !ioctl) {throw std::runtime_error("invalid libnvv4l2 ABI");}
    fd = open("/dev/v4l2-nvenc", O_RDWR | O_NONBLOCK | O_CLOEXEC);
    if (fd < 0) {fail("open /dev/v4l2-nvenc");}
    v4l2_capability caps{};
    call(VIDIOC_QUERYCAP, &caps, "NVENC QUERYCAP");
  }

  ~Driver()
  {
    if (fd >= 0) {close(fd);}
    if (library) {dlclose(library);}
  }

  void call(unsigned long command, void * arg, const char * operation)
  {
    if (ioctl(fd, command, arg) < 0) {fail(operation);}
  }

  void control(uint32_t id, int32_t value, const char * operation)
  {
    v4l2_ext_control control{};
    control.id = id;
    control.value = value;
    v4l2_ext_controls group{};
    group.ctrl_class = V4L2_CTRL_CLASS_MPEG;
    group.count = 1;
    group.controls = &control;
    call(VIDIOC_S_EXT_CTRLS, &group, operation);
  }

  uint32_t request(v4l2_buf_type type, uint32_t count)
  {
    v4l2_requestbuffers req{};
    req.type = type;
    req.memory = type == raw ? V4L2_MEMORY_DMABUF : V4L2_MEMORY_MMAP;
    req.count = count;
    call(VIDIOC_REQBUFS, &req, "NVENC REQBUFS");
    return req.count;
  }
};

struct Buffer
{
  v4l2_buffer buf{};
  v4l2_plane planes[VIDEO_MAX_PLANES]{};

  Buffer(v4l2_buf_type type, uint32_t index = 0)
  {
    buf.type = type;
    buf.index = index;
    buf.memory = type == raw ? V4L2_MEMORY_DMABUF : V4L2_MEMORY_MMAP;
    buf.m.planes = planes;
    buf.length = type == raw ? 2 : 1;
  }

  bool dequeue(Driver & driver)
  {
    if (driver.ioctl(driver.fd, VIDIOC_DQBUF, &buf) < 0) {
      if (errno == EAGAIN || errno == EINTR) {return false;}
      fail("NVENC DQBUF");
    }
    if (buf.flags & V4L2_BUF_FLAG_ERROR) {throw std::runtime_error("NVENC error buffer");}
    return true;
  }
};

// Only the compressed capture plane is exported and mapped. The raw input
// remains an opaque DMA-BUF shared with the VIC and the other pool readers.
struct Capture
{
  void * data{MAP_FAILED};
  int fd{-1};
  uint32_t size{};

  void map(Driver & driver, uint32_t index)
  {
    Buffer query(compressed, index);
    driver.call(VIDIOC_QUERYBUF, &query.buf, "NVENC QUERYBUF");
    v4l2_exportbuffer exp{};
    exp.type = compressed;
    exp.index = index;
    exp.flags = O_CLOEXEC;
    driver.call(VIDIOC_EXPBUF, &exp, "NVENC EXPBUF");
    fd = exp.fd;
    size = query.planes[0].length;
    data = mmap(nullptr, size, PROT_READ | PROT_WRITE, MAP_SHARED, fd,
      query.planes[0].m.mem_offset);
    if (data == MAP_FAILED) {fail("NVENC capture mmap");}
  }

  ~Capture()
  {
    if (data != MAP_FAILED) {munmap(data, size);}
    if (fd >= 0) {::close(fd);}
  }
};

// Inspect the first VCL NAL. A driver keyframe flag or an I slice alone is
// insufficient for a new decoder to join a running Annex B stream.
bool is_recovery_point(std::string_view bytes)
{
  unsigned parameters = 0;
  size_t pos = 0;
  while ((pos = bytes.find(std::string_view("\0\0\1", 3), pos)) != bytes.npos) {
    pos += 3;
    if (pos + 2 >= bytes.size()) {break;}
    const auto type = (static_cast<unsigned char>(bytes[pos]) >> 1) & 63;
    if (type >= 32 && type <= 34) {parameters |= 1U << (type - 32);}
    if (type < 32) {return (type == 19 || type == 20) && parameters == 7;}
    pos += 2;
  }
  throw std::runtime_error("NVENC missing Annex B picture");
}
}  // namespace

struct NvencH265::Impl
{
  aether_nv12_frame::Reader & reader;
  const uint64_t generation;
  const Config config;
  Imports imports;  // Outlives the driver and all queued buffers.
  Driver driver;
  std::array<Capture, 4> captures;
  uint32_t count{};
  bool output_on{}, capture_on{};
  uint64_t last_seq{};
  uint64_t sequence{};
  int64_t last_pts{};

  Impl(aether_nv12_frame::Reader & r, Config c)
  : reader(r), generation(r.generation()), config(c) {}

  ~Impl()
  {
    auto output = raw;
    auto capture = compressed;
    if (output_on) {driver.ioctl(driver.fd, VIDIOC_STREAMOFF, &output);}
    if (capture_on) {driver.ioctl(driver.fd, VIDIOC_STREAMOFF, &capture);}
  }

  void configure()
  {
    const auto & f = reader.format();
    if (!reader.connected() || !reader.slots() || f.y_offset || f.y_pitch != f.uv_pitch ||
      !config.fps || !config.idr_interval || config.idr_interval > INT32_MAX ||
      !config.bitrate_bps || config.bitrate_bps > INT32_MAX || !config.timeout_ms)
    {
      throw std::invalid_argument("invalid NVENC configuration or NV12 pitch layout");
    }
    imports.load(reader);
    driver.start();
    v4l2_format cap{};
    cap.type = compressed;
    cap.fmt.pix_mp.width = f.width;
    cap.fmt.pix_mp.height = f.height;
    cap.fmt.pix_mp.pixelformat = V4L2_PIX_FMT_H265;
    cap.fmt.pix_mp.num_planes = 1;
    cap.fmt.pix_mp.plane_fmt[0].sizeimage = 2 * 1024 * 1024;
    driver.call(VIDIOC_S_FMT, &cap, "NVENC H265 capture");
    v4l2_format input{};
    input.type = raw;
    auto & pix = input.fmt.pix_mp;
    pix.width = f.width;
    pix.height = f.height;
    pix.pixelformat = V4L2_PIX_FMT_NV12M;
    pix.num_planes = 2;
    pix.colorspace = f.matrix == aether_nv12_frame::Matrix::bt709 ?
      V4L2_COLORSPACE_REC709 : V4L2_COLORSPACE_SMPTE170M;
    driver.call(VIDIOC_S_FMT, &input, "NVENC NV12M input");
    if (cap.fmt.pix_mp.pixelformat != V4L2_PIX_FMT_H265 ||
      pix.pixelformat != V4L2_PIX_FMT_NV12M ||
      pix.width != f.width || pix.height != f.height || pix.num_planes != 2)
    {
      throw std::runtime_error("NVENC substituted format");
    }
    driver.control(V4L2_CID_MPEG_VIDEO_BITRATE, config.bitrate_bps, "NVENC bitrate");
    driver.control(V4L2_CID_MPEG_VIDEO_H265_PROFILE,
      V4L2_MPEG_VIDEO_H265_PROFILE_MAIN, "NVENC Main");
    driver.control(V4L2_CID_MPEG_VIDEO_BITRATE_MODE,
      V4L2_MPEG_VIDEO_BITRATE_MODE_CBR, "NVENC CBR");
    driver.control(V4L2_CID_MPEG_VIDEO_GOP_SIZE, config.idr_interval, "NVENC GOP");
    driver.control(V4L2_CID_MPEG_VIDEO_IDR_INTERVAL, config.idr_interval, "NVENC IDR interval");
    driver.control(V4L2_CID_MPEG_VIDEOENC_NUM_BFRAMES, 0, "NVENC B=0");
    driver.control(V4L2_CID_MPEG_VIDEOENC_INSERT_SPS_PPS_AT_IDR, 1, "NVENC repeat headers");
    driver.control(V4L2_CID_MPEG_VIDEOENC_INSERT_VUI, 1, "NVENC VUI");
    if (f.range == aether_nv12_frame::Range::full) {
      driver.control(V4L2_CID_MPEG_VIDEOENC_EXTEDED_COLORFORMAT, 1, "NVENC full range");
    }
    v4l2_streamparm rate{};
    rate.type = raw;
    rate.parm.output.timeperframe = {1, config.fps};
    driver.call(VIDIOC_S_PARM, &rate, "NVENC frame rate");

    // A stable device index per slot avoids rebinding imported DMA-BUFs.
    // The queued input depth is always one, irrespective of pool size.
    if (driver.request(raw, reader.slots()) < reader.slots()) {
      throw std::runtime_error("NVENC insufficient input indices");
    }
    count = driver.request(compressed, captures.size());
    if (!count || count > captures.size()) {throw std::runtime_error("NVENC capture count");}
    for (uint32_t i = 0; i < count; ++i) {captures[i].map(driver, i);}
    auto output = raw;
    auto capture = compressed;
    driver.call(VIDIOC_STREAMON, &output, "NVENC raw STREAMON");
    output_on = true;
    driver.call(VIDIOC_STREAMON, &capture, "NVENC capture STREAMON");
    capture_on = true;
    for (uint32_t i = 0; i < count; ++i) {queue_capture(i);}
  }

  void queue_capture(uint32_t index)
  {
    Buffer empty(compressed, index);
    driver.call(VIDIOC_QBUF, &empty.buf, "NVENC capture QBUF");
  }

  AccessUnit encode(const aether_nv12_frame::Frame & frame, bool request_idr)
  {
    if (!reader.connected() || !reader.holds(frame) || reader.generation() != generation ||
      frame.generation != generation || frame.seq <= last_seq || frame.stamp_ns <= 0)
    {
      throw std::invalid_argument("stale NVENC frame");
    }
    const auto & f = reader.format();
    const auto pts = std::max(frame.stamp_ns / 1000, last_pts + 1);
    if (request_idr && last_seq) {
      // R36.4.3 NvVideoEncoder::forceIDR() uses this control, with value zero.
      driver.control(V4L2_CID_MPEG_MFC51_VIDEO_FORCE_FRAME_TYPE, 0, "NVENC force IDR");
    }
    Buffer input(raw, frame.slot);
    input.buf.flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
    input.buf.timestamp = {pts / 1000000, pts % 1000000};
    // NVIDIA's NV12M import uses the same exported FD on both planes. The
    // surface carries padded pitch and UV offset; bytesused is visible payload.
    const auto descriptor = imports.surfaces.at(frame.slot)->surfaceList[0].bufferDesc;
    input.planes[0].m.fd = input.planes[1].m.fd = static_cast<int>(descriptor);
    input.planes[0].bytesused = f.width * f.height;
    input.planes[1].bytesused = input.planes[0].bytesused / 2;
    const auto deadline = Clock::now() + std::chrono::milliseconds(config.timeout_ms);
    driver.call(VIDIOC_QBUF, &input.buf, "NVENC DMA-BUF QBUF");

    AccessUnit au{frame, f.camera_id, pts, false, {}};
    bool released = false;
    while (!released || au.annex_b.empty()) {
      if (Clock::now() >= deadline) {
        throw std::runtime_error(released ? "NVENC capture timeout" : "NVENC input timeout");
      }
      Buffer done(raw);
      if (!released && done.dequeue(driver)) {
        if (done.buf.index != frame.slot || !reader.release(frame)) {
          throw std::runtime_error("NVENC DMA-BUF return failed");
        }
        released = true;
      }
      Buffer encoded(compressed);
      if (au.annex_b.empty() && encoded.dequeue(driver)) {
        const auto index = encoded.buf.index;
        const auto & plane = encoded.planes[0];
        if (index >= count || plane.bytesused <= plane.data_offset ||
          plane.bytesused > captures[index].size)
        {
          throw std::runtime_error("invalid NVENC capture");
        }
        const auto stamp = encoded.buf.timestamp;
        if (stamp.tv_sec != pts / 1000000 || stamp.tv_usec != pts % 1000000) {
          throw std::runtime_error("NVENC timestamp mismatch");
        }
        au.annex_b.assign(static_cast<const char *>(captures[index].data) + plane.data_offset,
          plane.bytesused - plane.data_offset);
        queue_capture(index);
      }
      if (!released || au.annex_b.empty()) {
        std::this_thread::sleep_for(std::chrono::microseconds(500));
      }
    }
    au.keyframe = is_recovery_point(au.annex_b);
    if ((!last_seq || request_idr) && !au.keyframe) {
      throw std::runtime_error("NVENC missing VPS/SPS/PPS + IDR");
    }
    last_seq = frame.seq;
    last_pts = pts;
    au.sequence = ++sequence;
    return au;
  }
};

NvencH265::NvencH265(aether_nv12_frame::Reader & reader, Config config)
: impl_(std::make_unique<Impl>(reader, config))
{
  impl_->configure();
}

NvencH265::~NvencH265() = default;

NvencH265::AccessUnit NvencH265::encode(const aether_nv12_frame::Frame & frame, bool request_idr)
{
  if (!impl_) {throw std::logic_error("retired NVENC encoder");}
  try {
    return impl_->encode(frame, request_idr);
  } catch (...) {
    auto & reader = impl_->reader;
    impl_.reset();  // STREAMOFF and close before dropping any borrowed descriptor.
    reader.disconnect();  // Producer quarantines any input without a confirmed DQBUF.
    throw;
  }
}
}  // namespace aether_vehicle_gateway
