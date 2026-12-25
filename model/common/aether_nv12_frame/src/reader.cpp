#include "aether_nv12_frame/cpu.hpp"
#include <chrono>
#include <iostream>
#include <stdexcept>
#include <sys/stat.h>
#include <thread>

using namespace aether_nv12_frame;
using namespace std::chrono_literals;

namespace
{
uint64_t hash_rows(const uint8_t * plane, uint32_t pitch, uint32_t width, uint32_t height)
{
  uint64_t hash = 14695981039346656037ULL;
  for (uint32_t row = 0; row < height; ++row) {
    for (uint32_t col = 0; col < width; ++col) {
      hash = (hash ^ plane[col]) * 1099511628211ULL;
    }
    plane += pitch;
  }
  return hash;
}
}

int main(int argc, char ** argv)
try {
  if (argc < 3 || argc > 5) {
    std::cerr << "usage: nv12_reader PATH FRAMES [HOLD_MS] [--test-memfd]\n";
    return 2;
  }
  const auto count = std::stoi(argv[2]);
  const auto hold = argc > 3 ? std::stoi(argv[3]) : 0;
  const auto test = argc > 4 && std::string(argv[4]) == "--test-memfd";
  if (count <= 0 || hold < 0 || (argc > 4 && !test)) {return 2;}
  Reader r;
  int received = 0;
  auto deadline = std::chrono::steady_clock::now() + 10s;
  while (received < count) {
    if (std::chrono::steady_clock::now() > deadline) {throw std::runtime_error("no fresh grant");}
    if (!r.connected()) {
      if (!r.connect(argv[1])) {std::this_thread::sleep_for(25ms); continue;}
      std::cout << "connected generation=" << r.generation() << " slots=" << r.slots()
                << " backend=" << (test ? "memfd" : "dma_buf") << std::endl;
    }
    const auto frame = r.acquire();
    if (!frame) {std::this_thread::sleep_for(1ms); continue;}
    const auto & f = r.format();
    const auto fd = r.fd(frame->slot);
    struct stat st{};
    if (fstat(fd, &st)) {throw std::runtime_error("fstat failed");}
    CpuView view(fd, f, test ? Backend::test_memfd : Backend::dma_buf);
    const auto y = hash_rows(view.y(), f.y_pitch, f.width, f.height);
    const auto uv = hash_rows(view.uv(), f.uv_pitch, f.width, f.height / 2);
    if (!view.finish()) {throw std::runtime_error("DMA_BUF_SYNC_END failed");}
    if (hold) {std::this_thread::sleep_for(std::chrono::milliseconds(hold));}
    const bool returned = r.release(*frame);
    std::cout << "generation=" << frame->generation << " seq=" << frame->seq
              << " stamp_ns=" << frame->stamp_ns << " slot=" << frame->slot
              << " dev=" << st.st_dev << " ino=" << st.st_ino
              << " y=" << y << " uv=" << uv << " returned=" << returned << std::endl;
    if (returned) {++received; deadline = std::chrono::steady_clock::now() + 10s;}
  }
  return 0;
} catch (const std::exception & e) {
  std::cerr << e.what() << '\n';
  return 1;
}
