#include "aether_nv12_frame/cpu.hpp"

#include <atomic>
#include <chrono>
#include <cstring>
#include <filesystem>
#include <fcntl.h>
#include <iostream>
#include <stdexcept>
#include <sys/mman.h>
#include <sys/stat.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <sys/wait.h>
#include <thread>
#include <unistd.h>

using namespace aether_nv12_frame;
using namespace std::chrono_literals;

namespace
{
#define CHECK(condition) do {if (!(condition)) {throw std::runtime_error( \
    std::to_string(__LINE__) + ": " #condition);}} while (0)

const Format format{"camera-1", "color_optical_frame", 64, 32, 64, 3200, 96, 128};
constexpr size_t bytes = 8192;

struct Buffers {
  std::vector<int> fds;
  explicit Buffers(int count)
  {
    for (int i = 0; i < count; ++i) {
      int fd = memfd_create("nv12-test", MFD_CLOEXEC);
      CHECK(fd >= 0 && ftruncate(fd, bytes) == 0);
      fds.push_back(fd);
    }
  }
  ~Buffers() {for (auto fd : fds) {close(fd);}}
};

template<class F>
void until(F predicate)
{
  const auto deadline = std::chrono::steady_clock::now() + 4s;
  while (!predicate()) {
    CHECK(std::chrono::steady_clock::now() < deadline);
    std::this_thread::sleep_for(1ms);
  }
}

struct Running {
  Buffers buffers;
  Producer producer;
  std::atomic<uint32_t> events{}, last{};
  std::jthread worker;
  Running(const std::string & path, int count, int limit = 2, int timeout = 2000)
  : buffers(count), producer(path, format, buffers.fds, limit, timeout),
    worker([this](std::stop_token token) {
      while (!token.stop_requested()) {
        if (auto count = producer.service()) {
          last = count;
          ++events;
        }
        std::this_thread::sleep_for(1ms);
      }
    }) {}
};

void peer(const std::string & path, uint64_t inode, bool crash)
{
  Reader r;
  until([&] {return r.connect(path);});
  CHECK(r.slots() == 6 && r.format().camera_id == format.camera_id);
  std::optional<Frame> frame;
  until([&] {frame = r.acquire(); return frame.has_value();});
  CHECK(r.metadata(0).empty() && r.metadata(1) == std::vector<uint8_t>({1, 0, 255}));
  CHECK(r.metadata(5) == std::vector<uint8_t>(2048, 0xa5));
  CHECK(frame->seq == 101 && frame->stamp_ns == 900001);
  const int fd = r.fd(frame->slot);
  struct stat st{};
  CHECK(fstat(fd, &st) == 0 && st.st_ino == inode && (fcntl(fd, F_GETFD) & FD_CLOEXEC));
  CpuView view(fd, r.format(), Backend::test_memfd);
  CHECK(view.y()[31 * format.y_pitch + 63] == 70 && view.uv()[15 * format.uv_pitch + 63] == 155);
  std::cout << "reader pid=" << getpid() << " inode=" << inode << " seq=" << frame->seq
            << " generation=" << frame->generation << std::endl;
  if (crash) {std::this_thread::sleep_for(40ms); _exit(17);}
  std::this_thread::sleep_for(80ms);
  CHECK(view.y()[0] == 70 && view.finish() && !view.y());
  CHECK(r.release(*frame) && !r.release(*frame));
}

void processes(const std::string & path)
{
  Buffers storage(6);
  std::vector<std::vector<uint8_t>> metadata(6);
  metadata[1] = {1, 0, 255};
  metadata[5].assign(2049, 0xa5);
  bool oversize = false;
  try {Producer bad(path, format, storage.fds, 2, 1000, metadata);}
  catch (const std::invalid_argument &) {oversize = true;}
  CHECK(oversize);
  metadata[5].resize(2048);
  Producer p(path, format, storage.fds, 2, 1000, metadata);
  const auto slot = p.reserve().value();
  const auto fd = storage.fds[slot];
  struct stat st{};
  CHECK(fstat(fd, &st) == 0);
  auto * data = static_cast<uint8_t *>(mmap(nullptr, bytes, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0));
  CHECK(data != MAP_FAILED);
  std::memset(data + format.y_offset, 70, format.y_pitch * format.height);
  std::memset(data + format.uv_offset, 155, format.uv_pitch * format.height / 2);
  CHECK(munmap(data, bytes) == 0);
  bool rejected = false;
  try {CpuView wrong(fd, format);} catch (const std::system_error &) {rejected = true;}
  CHECK(rejected);  // no silent DMA sync fallback
  std::cout << "writer pid=" << getpid() << " inode=" << st.st_ino << std::endl;
  const auto inode = std::to_string(st.st_ino);
  pid_t children[3];
  for (int i = 0; i < 3; ++i) {
    children[i] = fork();
    CHECK(children[i] >= 0);
    if (!children[i]) {
      execl("/proc/self/exe", "test_pool", path.c_str(), inode.c_str(), i == 2 ? "1" : "0",
        static_cast<char *>(nullptr));
      _exit(99);
    }
  }
  until([&] {p.service(); return p.stats().readers == 3;});
  CHECK(!p.stats().in_flight);
  p.publish(slot, 101, 900001);
  until([&] {p.service(); return p.stats().in_flight >= 2;});
  for (auto pid : children) {
    int status{};
    until([&] {p.service(); return waitpid(pid, &status, WNOHANG) == pid;});
    CHECK(WIFEXITED(status) && WEXITSTATUS(status) == (pid == children[2] ? 17 : 0));
  }
  until([&] {p.service(); return !p.stats().readers;});
  CHECK(p.stats().released == 2 && !p.stats().in_flight && p.stats().quarantined == 1);
  for (int i = 0; i < 5; ++i) {CHECK(p.reserve().value() != slot);}
  CHECK(!p.reserve() && p.stats().full == 1);
}

void invalid_handshake(const std::string & path)
{
  const int server = socket(AF_UNIX, SOCK_SEQPACKET | SOCK_CLOEXEC, 0);
  CHECK(server >= 0);
  sockaddr_un addr{};
  addr.sun_family = AF_UNIX;
  std::strcpy(addr.sun_path, path.c_str());
  CHECK(bind(server, reinterpret_cast<sockaddr *>(&addr), sizeof(addr)) == 0);
  CHECK(listen(server, 2) == 0);
  Reader reader;
  // An accepted but silent connection cannot block a reconnect indefinitely.
  CHECK(!reader.connect(path, 10) && reader.slots() == 0);
  CHECK(close(accept(server, nullptr, nullptr)) == 0);
  Buffers storage(1);
  std::jthread sender([&] {
    const int client = accept(server, nullptr, nullptr);
    CHECK(client >= 0);
    // Truncate both the data and SCM_RIGHTS list. The kernel closes excess rights,
    // the reader must close the partial set installed in its descriptor table.
    std::vector<uint8_t> oversized(40000);
    iovec payload{oversized.data(), oversized.size()};
    const int handles = 17;
    alignas(cmsghdr) char control[CMSG_SPACE(handles * sizeof(int))]{};
    msghdr msg{};
    msg.msg_iov = &payload;
    msg.msg_iovlen = 1;
    msg.msg_control = control;
    msg.msg_controllen = sizeof(control);
    auto * c = CMSG_FIRSTHDR(&msg);
    c->cmsg_level = SOL_SOCKET;
    c->cmsg_type = SCM_RIGHTS;
    c->cmsg_len = CMSG_LEN(handles * sizeof(int));
    for (int i = 0; i < handles; ++i) {
      std::memcpy(CMSG_DATA(c) + i * sizeof(int), storage.fds.data(), sizeof(int));
    }
    CHECK(sendmsg(client, &msg, MSG_NOSIGNAL) == ssize_t(oversized.size()));
    close(client);
  });
  CHECK(!reader.connect(path) && !reader.connected() && !reader.slots());
  sender.join();
  CHECK(close(server) == 0 && unlink(path.c_str()) == 0);
}

void lifecycle(const std::string & path)
{
  Reader r;
  Frame old;
  {
    Running rig(path, 8, 1);
    auto & p = rig.producer;
    CHECK(r.connect(path) && r.metadata(0).empty() && !r.acquire());
    const auto a = p.reserve().value();
    CHECK(!r.acquire());
    old = p.publish(a, 1, 10);
    auto wrong = old;
    ++wrong.stamp_ns;
    CHECK(!r.acquire(wrong) && r.acquire(old) == old);
    CHECK(r.holds(old) && !r.holds(wrong) && !r.release(wrong));
    for (uint64_t seq = 2; seq <= 16; ++seq) {
      auto slot = p.reserve().value();
      CHECK(slot != a);
      p.publish(slot, seq, seq * 10);
    }
    CHECK(!r.acquire());
    CHECK(r.release(old) && !r.holds(old));
    auto latest = r.acquire().value();
    CHECK(latest.seq == 16 && r.release(latest));
    until([&] {return p.stats().released == 2;});
    CHECK(p.stats().skipped == 14);
    r.disconnect();
    CHECK(r.connect(path) && !r.acquire(old));
    auto f = r.acquire().value();
    CHECK(f.seq == 16 && r.release(f));
    r.disconnect();
    CHECK(r.connect(path));
    old = r.acquire().value();
  }
  Running next(path, 6, 2, 100);
  auto & p = next.producer;
  CHECK(!r.acquire() && !r.connected() && r.connect(path));
  CHECK(r.generation() != old.generation && !r.acquire(old) && !r.release(old));
  auto slot = p.reserve().value();
  auto fresh = p.publish(slot, 1, 11);
  CHECK(r.acquire(fresh) == fresh);
  until([&] {return next.events == 1;});
  CHECK(next.last == 1 && p.stats().quarantined == 1);
  CHECK(!r.holds(fresh) && !r.release(fresh));
  CHECK(r.connect(path) && !r.acquire(fresh));
  for (int i = 0; i < 64; ++i) {
    r.disconnect();
    CHECK(r.connect(path));
    auto s = p.reserve().value();
    CHECK(s != slot);
    p.cancel(s);
  }
  CHECK(!p.stats().in_flight);
}

void quarantine_events(const std::string & path, uint32_t slots)
{
  Running rig(path, slots, 2, 1000);
  auto & p = rig.producer;
  const auto generation = p.generation();
  std::vector<uint32_t> held;
  for (uint32_t i = 0; i < slots; ++i) {held.push_back(p.reserve().value());}
  CHECK(!p.reserve() && p.stats().full == 1);
  for (auto slot : held) {p.cancel(slot);}
  Reader reader;
  CHECK(reader.connect(path));
  const auto first = p.publish(p.reserve().value(), 1, 1);
  CHECK(reader.acquire(first) == first && reader.release(first));
  reader.disconnect();
  until([&] {return !p.stats().readers;});
  CHECK(p.stats().released == 1 && !p.stats().quarantined && !rig.events);
  for (uint32_t i = 1; i <= slots; ++i) {
    CHECK(reader.connect(path));
    auto frame = p.publish(p.reserve().value(), i + 1, i + 1);
    CHECK(reader.acquire(frame) == frame);
    reader.disconnect();  // Abandon one claimed slot, including the last one.
    until([&] {return rig.events == i;});
    CHECK(rig.last == i && p.stats().quarantined == i);
  }
  CHECK(!p.reserve() && reader.connect(path));
  reader.disconnect();
  until([&] {return !p.stats().readers;});
  CHECK(!p.reserve() && rig.events == slots && p.generation() == generation);
}

size_t handles()
{
  auto it = std::filesystem::directory_iterator("/proc/self/fd");
  return std::distance(it, std::filesystem::directory_iterator{});
}
}  // namespace

int main(int argc, char ** argv)
try {
  if (argc == 4) {peer(argv[1], std::stoull(argv[2]), argv[3][0] == '1'); return 0;}
  char temp[] = "/tmp/nv12-XXXXXX";
  CHECK(mkdtemp(temp));
  const auto path = std::string(temp) + "/test.sock";
  const auto before = handles();
  invalid_handshake(path);
  processes(path);
  lifecycle(path);
  quarantine_events(path, 6);
  quarantine_events(path, 8);
  CHECK(handles() == before);
  CHECK(unlink((path + ".lock").c_str()) == 0 && rmdir(temp) == 0);
  std::cout << "PASS timeout, truncated handshake, 6/8 slots, SCM_RIGHTS, metadata 0/3/2048 + reject 2049, read sync, crash, saturation, late claim, "
            << "slow client, timeout quarantine, change-only events through exhaustion, rebuild, reconnect, fd delta=0\n";
  return 0;
} catch (const std::exception & e) {
  std::cerr << e.what() << '\n';
  return 1;
}
