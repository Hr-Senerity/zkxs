#include "aether_nv12_frame/pool.hpp"

#include <algorithm>
#include <array>
#include <cerrno>
#include <chrono>
#include <cstring>
#include <fcntl.h>
#include <mutex>
#include <poll.h>
#include <stdexcept>
#include <system_error>
#include <sys/file.h>
#include <sys/random.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/un.h>
#include <unistd.h>
#include <utility>

namespace aether_nv12_frame
{
namespace
{
using Clock = std::chrono::steady_clock;
using Ms = std::chrono::milliseconds;
constexpr size_t capacity = 16;
constexpr size_t max_clients = 8;
constexpr uint32_t version = 0x4e563102;  // NV1, version 2, local Linux ABI
constexpr size_t max_blob = 2048;
struct ImportData {
  uint32_t lengths[capacity]{};
  uint8_t bytes[capacity][max_blob]{};
};
enum Kind : uint32_t { hello = 1, claim, grant, empty, done };
struct Packet {
  uint32_t magic{version}, kind{};
  uint64_t generation{}, seq{};
  int64_t stamp{};
  uint32_t slot{}, count{};
  uint32_t width{}, height{}, y_offset{}, uv_offset{}, y_pitch{}, uv_pitch{}, matrix{}, range{};
  char camera[96]{}, optical[96]{};
};
static_assert(sizeof(Packet) == 264);

void require(bool value, const char * what)
{
  if (!value) {throw std::invalid_argument(what);}
}

int checked(int fd, const char * what)
{
  if (fd == -1) {throw std::system_error(errno, std::generic_category(), what);}
  return fd;
}

struct Fd {
  int value;
  Fd() : value(-1) {}
  explicit Fd(int fd) : value(fd) {}
  ~Fd() {if (value >= 0) {::close(value);}}
  Fd(Fd && other) noexcept : value(std::exchange(other.value, -1)) {}
  Fd & operator=(Fd && other) noexcept
  {
    std::swap(value, other.value);
    return *this;
  }
};

sockaddr_un address(const std::string & path)
{
  sockaddr_un addr{};
  addr.sun_family = AF_UNIX;
  require(!path.empty() && path.size() < sizeof(addr.sun_path) &&
    path.find('\0') == std::string::npos, "invalid socket path");
  std::memcpy(addr.sun_path, path.c_str(), path.size() + 1);
  return addr;
}

Fd channel()
{
  return Fd(checked(socket(AF_UNIX, SOCK_SEQPACKET | SOCK_CLOEXEC | SOCK_NONBLOCK, 0), "socket"));
}

bool trusted(int fd)
{
  ucred cred{};
  socklen_t len = sizeof(cred);
  return getsockopt(fd, SOL_SOCKET, SO_PEERCRED, &cred, &len) == 0 &&
    len == sizeof(cred) && cred.uid == geteuid();
}

bool valid(const Format & f)
{
  const auto name = [](const std::string & s) {
    return !s.empty() && s.size() < 96 && s.find('\0') == std::string::npos;
  };
  return name(f.camera_id) && name(f.optical_frame) &&
    f.width && f.height && !(f.width % 2) && !(f.height % 2) &&
    f.width <= 16384 && f.height <= 16384 &&
    f.y_pitch >= f.width && f.uv_pitch >= f.width &&
    uint64_t(f.y_offset) + uint64_t(f.y_pitch) * f.height <= f.uv_offset &&
    uint64_t(f.uv_offset) + uint64_t(f.uv_pitch) * (f.height / 2) <= UINT32_MAX &&
    (f.matrix == Matrix::bt601 || f.matrix == Matrix::bt709) &&
    (f.range == Range::limited || f.range == Range::full);
}

bool fits(int fd, const Format & f)
{
  struct stat info{};
  return fstat(fd, &info) == 0 && info.st_size >=
    int64_t(f.uv_offset) + int64_t(f.uv_pitch) * (f.height / 2);
}

Packet message(Kind kind, const Frame & frame)
{
  Packet p;
  p.kind = kind;
  p.generation = frame.generation;
  p.seq = frame.seq;
  p.stamp = frame.stamp_ns;
  p.slot = frame.slot;
  return p;
}

Frame key(const Packet & p) {return {p.generation, p.seq, p.stamp, p.slot};}

bool send_packet(int fd, Packet p, const std::vector<Fd> * fds = nullptr, ImportData * imports = nullptr)
{
  const size_t extra = imports ? sizeof(ImportData) : 0;
  iovec io[]{{&p, sizeof(p)}, {imports, extra}};
  msghdr msg{};
  msg.msg_iov = io;
  msg.msg_iovlen = imports ? 2 : 1;
  alignas(cmsghdr) char control[CMSG_SPACE(sizeof(int) * capacity)]{};
  if (fds) {
    const auto bytes = sizeof(int) * fds->size();
    msg.msg_control = control;
    msg.msg_controllen = CMSG_SPACE(bytes);
    auto * c = CMSG_FIRSTHDR(&msg);
    c->cmsg_level = SOL_SOCKET;
    c->cmsg_type = SCM_RIGHTS;
    c->cmsg_len = CMSG_LEN(bytes);
    for (size_t i = 0; i < fds->size(); ++i) {
      std::memcpy(CMSG_DATA(c) + sizeof(int) * i, &fds->at(i).value, sizeof(int));
    }
  }
  return sendmsg(fd, &msg, MSG_DONTWAIT | MSG_NOSIGNAL) == ssize_t(sizeof(p) + extra);
}

// 1 packet, 0 would block, -1 broken channel. Own received FDs even on malformed packets.
int receive(int fd, Packet & p, std::vector<Fd> * out = nullptr, ImportData * imports = nullptr)
{
  const size_t extra = imports ? sizeof(ImportData) : 0;
  iovec io[]{{&p, sizeof(p)}, {imports, extra}};
  msghdr msg{};
  msg.msg_iov = io;
  msg.msg_iovlen = imports ? 2 : 1;
  alignas(cmsghdr) char control[CMSG_SPACE(sizeof(int) * capacity)]{};
  if (out) {
    msg.msg_control = control;
    msg.msg_controllen = sizeof(control);
    out->reserve(capacity);
  }
  auto n = recvmsg(fd, &msg, MSG_DONTWAIT | MSG_CMSG_CLOEXEC);
  if (n < 0) {return errno == EAGAIN || errno == EINTR ? 0 : -1;}
  for (auto * c = CMSG_FIRSTHDR(&msg); c; c = CMSG_NXTHDR(&msg, c)) {
    if (c->cmsg_level != SOL_SOCKET || c->cmsg_type != SCM_RIGHTS || !out) {return -1;}
    for (size_t i = 0; i + sizeof(int) <= c->cmsg_len - CMSG_LEN(0); i += sizeof(int)) {
      int handle;
      std::memcpy(&handle, CMSG_DATA(c) + i, sizeof(int));
      out->emplace_back(handle);
    }
  }
  return n == ssize_t(sizeof(p) + extra) && !(msg.msg_flags & (MSG_CTRUNC | MSG_TRUNC)) &&
    p.magic == version ? 1 : -1;
}

bool wait_packet(int fd, Packet & packet, int timeout, std::vector<Fd> * out = nullptr, ImportData * imports = nullptr)
{
  pollfd item{fd, POLLIN, 0};
  return timeout >= 0 && poll(&item, 1, timeout) == 1 &&
    receive(fd, packet, out, imports) == 1;
}

struct Client {
  Fd socket;
  uint64_t last{};
  std::array<std::optional<Clock::time_point>, capacity> held{};
};
struct Slot {
  Frame frame{};
  uint32_t users{};
  bool writing{}, retired{};
};
}  // namespace

struct Producer::Impl {
  std::mutex mutex;
  std::string path;
  Fd lock, listener;
  Packet hello_packet;
  ImportData imports;
  std::vector<Fd> fds;
  std::vector<Slot> slots;
  std::vector<Client> clients;
  uint32_t limit;
  Ms timeout;
  Frame latest{};
  Stats counts{};

  ~Impl()
  {
    if (!path.empty()) {unlink(path.c_str());}
  }

  void drop(Client & c)
  {
    for (size_t i = 0; i < slots.size(); ++i) {
      if (c.held[i]) {
        --slots[i].users;
        --counts.in_flight;
        if (!slots[i].retired) {
          slots[i].retired = true;
          ++counts.quarantined;
        }
      }
    }
    ++counts.disconnected;
  }

  bool handle(Client & c, const Packet & p, Clock::time_point now)
  {
    if (p.generation != hello_packet.generation || p.slot >= slots.size()) {
      ++counts.rejected;
      return false;
    }
    if (p.kind == done) {
      auto & s = slots[p.slot];
      if (s.frame != key(p) || !c.held[p.slot]) {
        ++counts.rejected;
        return false;
      }
      c.held[p.slot].reset();
      --s.users;
      --counts.in_flight;
      ++counts.released;
      return true;
    }
    if (p.kind != claim) {return false;}
    const auto wanted = p.seq ? key(p) : latest;
    auto & s = slots[wanted.slot];
    const auto held = std::count_if(c.held.begin(), c.held.end(),
      [](const auto & entry) {return entry.has_value();});
    if (!wanted.seq || wanted.seq <= c.last || wanted != latest ||
      wanted != s.frame || s.retired || s.writing ||
      held >= limit)
    {
      if (p.seq) {++counts.rejected;}
      return send_packet(c.socket.value, message(empty, {p.generation}));
    }
    if (!send_packet(c.socket.value, message(grant, wanted))) {return false;}
    if (c.last && wanted.seq > c.last + 1) {counts.skipped += wanted.seq - c.last - 1;}
    c.last = wanted.seq;
    c.held[wanted.slot] = now;
    ++s.users;
    ++counts.in_flight;
    return true;
  }
};

Producer::Producer(const std::string & path, const Format & f, const std::vector<int> & fds,
  uint32_t max_in_flight, int timeout_ms,
  const std::vector<std::vector<uint8_t>> & metadata) : impl_(std::make_unique<Impl>())
{
  auto & x = *impl_;
  require(valid(f) && !fds.empty() && fds.size() <= capacity && max_in_flight &&
    timeout_ms > 0, "invalid NV12 pool");
  require(metadata.empty() || metadata.size() == fds.size(), "one import blob per slot");
  for (size_t i = 0; i < metadata.size(); ++i) {
    require(metadata[i].size() <= max_blob, "NV12 import blob exceeds 2048 bytes");
    x.imports.lengths[i] = metadata[i].size();
    std::copy(metadata[i].begin(), metadata[i].end(), x.imports.bytes[i]);
  }
  x.limit = max_in_flight;
  x.timeout = Ms(timeout_ms);
  x.slots.resize(fds.size());
  for (auto fd : fds) {
    require(fits(fd, f), "NV12 allocation too small");
    struct stat a{};
    checked(fstat(fd, &a), "fstat");
    for (auto & other : x.fds) {
      struct stat b{};
      checked(fstat(other.value, &b), "fstat");
      require(a.st_dev != b.st_dev || a.st_ino != b.st_ino, "aliased NV12 slots");
    }
    x.fds.push_back(Fd(checked(fcntl(fd, F_DUPFD_CLOEXEC, 0), "dup")));
  }
  auto & h = x.hello_packet;
  require(getrandom(&h.generation, sizeof(h.generation), 0) == sizeof(h.generation) &&
    h.generation, "cannot generate pool generation");
  h.kind = hello;
  h.count = fds.size();
  h.width = f.width;
  h.height = f.height;
  h.y_pitch = f.y_pitch;
  h.uv_pitch = f.uv_pitch;
  h.y_offset = f.y_offset;
  h.uv_offset = f.uv_offset;
  h.matrix = static_cast<uint32_t>(f.matrix);
  h.range = static_cast<uint32_t>(f.range);
  std::strcpy(h.camera, f.camera_id.c_str());
  std::strcpy(h.optical, f.optical_frame.c_str());
  const auto addr = address(path);
  x.lock = Fd(checked(open((path + ".lock").c_str(),
    O_CREAT | O_RDWR | O_CLOEXEC | O_NOFOLLOW, 0600), "pool lock"));
  checked(flock(x.lock.value, LOCK_EX | LOCK_NB), "pool already running");
  struct stat prev{};
  if (lstat(path.c_str(), &prev) == 0) {
    require(S_ISSOCK(prev.st_mode) && prev.st_uid == geteuid(), "unsafe socket path");
    checked(unlink(path.c_str()), "stale socket");
  }
  x.listener = channel();
  checked(bind(x.listener.value, reinterpret_cast<const sockaddr *>(&addr), sizeof(addr)), "bind");
  x.path = path;
  checked(chmod(path.c_str(), 0600), "chmod");
  checked(listen(x.listener.value, max_clients), "listen");
}

Producer::~Producer() = default;

uint32_t Producer::service()
{
  auto & x = *impl_;
  std::lock_guard guard(x.mutex);
  const auto now = Clock::now();
  const auto before = x.counts.quarantined;
  std::erase_if(x.clients, [&](Client & c) {
    // Drain releases before checking timeout/HUP; cap work per peer per service round.
    for (unsigned i = 0; i < 32; ++i) {
      Packet p;
      const auto n = receive(c.socket.value, p);
      if (n == 0) {break;}
      if (n < 0 || !x.handle(c, p, now)) {x.drop(c); return true;}
    }
    for (const auto & time : c.held) {
      if (time && now - *time >= x.timeout) {x.drop(c); return true;}
    }
    return false;
  });
  for (unsigned i = 0; i < max_clients; ++i) {
    Fd fd(accept4(x.listener.value, nullptr, nullptr, SOCK_NONBLOCK | SOCK_CLOEXEC));
    if (fd.value < 0) {break;}
    if (x.clients.size() < max_clients && trusted(fd.value) &&
      send_packet(fd.value, x.hello_packet, &x.fds, &x.imports))
    {
      x.clients.push_back(Client{std::move(fd)});
    } else {
      ++x.counts.rejected;
    }
  }
  x.counts.readers = x.clients.size();
  return x.counts.quarantined == before ? 0u : static_cast<uint32_t>(x.counts.quarantined);
}

std::optional<uint32_t> Producer::reserve()
{
  auto & x = *impl_;
  std::lock_guard guard(x.mutex);
  for (uint32_t i = 1; i <= x.slots.size(); ++i) {
    const auto index = (x.latest.slot + i) % x.slots.size();
    auto & s = x.slots[index];
    if (!s.users && !s.writing && !s.retired) {
      s.writing = true;
      s.frame = {};
      return index;
    }
  }
  ++x.counts.full;
  return {};
}

Frame Producer::publish(uint32_t slot, uint64_t seq, int64_t stamp_ns)
{
  auto & x = *impl_;
  std::lock_guard guard(x.mutex);
  auto & s = x.slots.at(slot);
  require(s.writing && seq > x.latest.seq && stamp_ns > 0, "invalid NV12 publication");
  s.writing = false;
  s.frame = {generation(), seq, stamp_ns, slot};
  x.latest = s.frame;
  ++x.counts.published;
  return s.frame;
}

void Producer::cancel(uint32_t slot)
{
  std::lock_guard guard(impl_->mutex);
  auto & s = impl_->slots.at(slot);
  require(s.writing, "not reserved");
  s.writing = false;
}

Stats Producer::stats() const
{
  std::lock_guard guard(impl_->mutex);
  return impl_->counts;
}

uint64_t Producer::generation() const {return impl_->hello_packet.generation;}

struct Reader::Impl {
  Fd socket;
  Format format;
  std::vector<std::vector<uint8_t>> metadata;
  uint64_t generation{}, last{};
  std::vector<Fd> fds;
  std::array<Frame, capacity> held{};
};

Reader::Reader() : impl_(std::make_unique<Impl>()) {}
Reader::~Reader() = default;
void Reader::disconnect() {*impl_ = Impl{};}
const Format & Reader::format() const {return impl_->format;}
uint64_t Reader::generation() const {return impl_->generation;}
int Reader::fd(uint32_t slot) const {return impl_->fds.at(slot).value;}
uint32_t Reader::slots() const {return impl_->fds.size();}
const std::vector<uint8_t> & Reader::metadata(uint32_t slot) const
{
  return impl_->metadata.at(slot);
}
bool Reader::connected() const
{
  if (impl_->socket.value < 0) {return false;}
  pollfd state{impl_->socket.value, POLLRDHUP, 0};
  return poll(&state, 1, 0) == 0;
}

bool Reader::connect(const std::string & path, int timeout_ms)
{
  disconnect();
  auto s = channel();
  const auto addr = address(path);
  if (::connect(s.value, reinterpret_cast<const sockaddr *>(&addr), sizeof(addr)) ||
    !trusted(s.value)) {return false;}
  Packet h;
  ImportData imports;
  std::vector<Fd> fds;
  if (!wait_packet(s.value, h, timeout_ms, &fds, &imports) || h.kind != hello || !h.generation ||
    !h.count || h.count != fds.size() || h.camera[95] || h.optical[95]) {return false;}
  Format fmt{h.camera, h.optical, h.width, h.height, h.y_offset, h.uv_offset,
    h.y_pitch, h.uv_pitch, static_cast<Matrix>(h.matrix), static_cast<Range>(h.range)};
  if (!valid(fmt)) {return false;}
  for (auto & item : fds) {
    if (!fits(item.value, fmt)) {return false;}
  }
  std::vector<std::vector<uint8_t>> metadata;
  for (size_t i = 0; i < capacity; ++i) {
    const auto size = imports.lengths[i];
    if (size > max_blob || (i >= h.count && size)) {return false;}
    if (i < h.count) {metadata.emplace_back(imports.bytes[i], imports.bytes[i] + size);}
  }
  impl_->metadata = std::move(metadata);
  impl_->socket = std::move(s);
  impl_->generation = h.generation;
  impl_->format = fmt;
  impl_->fds = std::move(fds);
  return true;
}

std::optional<Frame> Reader::acquire(std::optional<Frame> requested, int timeout_ms)
{
  auto & x = *impl_;
  if (!connected() || (requested && (requested->generation != generation() ||
    requested->slot >= slots() || requested->seq <= x.last || requested->stamp_ns <= 0)))
  {
    return {};
  }
  Packet reply;
  if (send_packet(x.socket.value, message(claim, requested.value_or(Frame{generation()}))) &&
    wait_packet(x.socket.value, reply, timeout_ms) && reply.generation == generation())
  {
    if (reply.kind == empty) {return {};}
    auto f = key(reply);
    if (reply.kind == grant && f.slot < slots() && f.seq > x.last && f.stamp_ns > 0 &&
      !x.held[f.slot].seq && (!requested || f == *requested))
    {
      x.last = f.seq;
      x.held[f.slot] = f;
      return f;
    }
  }
  // No further grants on this channel. Keep descriptors alive for existing async users.
  x.socket = Fd{};
  return {};
}

bool Reader::holds(const Frame & f) const
{
  return connected() && f.seq && f.slot < slots() && f == impl_->held[f.slot];
}

bool Reader::release(const Frame & f)
{
  if (!connected() || !f.seq || f.slot >= slots() || f != impl_->held[f.slot]) {return false;}
  if (!send_packet(impl_->socket.value, message(done, f))) {
    impl_->socket = Fd{};
    return false;
  }
  impl_->held[f.slot] = {};
  return true;
}
}  // namespace aether_nv12_frame
