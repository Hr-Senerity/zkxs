// Cross-container fixture. This intentionally supplies memfd, never a hardware allocation.
#include "aether_nv12_frame/pool.hpp"

#include <chrono>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <stdexcept>
#include <sys/mman.h>
#include <sys/stat.h>
#include <thread>
#include <unistd.h>

using namespace aether_nv12_frame;
using namespace std::chrono_literals;

int main(int argc, char ** argv)
try {
  if (argc != 2) {return 2;}
  const Format fmt{"test", "rgb_optical_frame", 1280, 720, 128, 1013888, 1408, 1408};
  const size_t bytes = fmt.uv_offset + fmt.uv_pitch * 360;
  std::vector<int> fds;
  for (int i = 0; i < 6; ++i) {
    int fd = memfd_create("fixture", MFD_CLOEXEC);
    if (fd < 0 || ftruncate(fd, bytes)) {throw std::runtime_error("memfd");}
    fds.push_back(fd);
  }
  Producer p(argv[1], fmt, fds);
  const auto deadline = std::chrono::steady_clock::now() + 30s;
  auto pump = [&](auto condition) {
    while (!condition()) {
      if (std::chrono::steady_clock::now() > deadline) {throw std::runtime_error("readers timeout");}
      p.service();
      std::this_thread::sleep_for(1ms);
    }
  };
  pump([&] {return p.stats().readers == 2;});
  for (unsigned i = 1; i <= 12; ++i) {
    const auto slot = p.reserve().value();
    const auto fd = fds[slot];
    auto * data = static_cast<uint8_t *>(mmap(nullptr, bytes, PROT_WRITE, MAP_SHARED, fd, 0));
    if (data == MAP_FAILED) {throw std::runtime_error("mmap");}
    std::memset(data + fmt.y_offset, 16 + i, fmt.y_pitch * 720);
    std::memset(data + fmt.uv_offset, 128 + i, fmt.uv_pitch * 360);
    struct stat st{};
    if (munmap(data, bytes) || fstat(fd, &st)) {throw std::runtime_error("fixture");}
    auto frame = p.publish(slot, i, 1000000000 + i * 33333333LL);
    std::cout << "generation=" << frame.generation << " seq=" << frame.seq
              << " stamp_ns=" << frame.stamp_ns << " slot=" << slot
              << " dev=" << st.st_dev << " ino=" << st.st_ino << std::endl;
    pump([&] {return p.stats().released == 2 * i;});
  }
  for (int fd : fds) {close(fd);}
  std::cout << "released=" << p.stats().released << " quarantined=" << p.stats().quarantined << '\n';
  return 0;
} catch (const std::exception & e) {
  std::cerr << e.what() << '\n';
  return 1;
}
