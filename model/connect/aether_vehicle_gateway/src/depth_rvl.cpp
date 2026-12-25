#include "aether_vehicle_gateway/depth_rvl.hpp"

namespace aether_vehicle_gateway
{
std::string encode_depth_rvl(std::span<const std::uint16_t> pixels)
{
  if (pixels.empty() || pixels.size() > 320 * 180) {
    return {};
  }
  // RVL packs high nibbles first in each little-endian 32-bit word.
  std::string out;
  out.reserve(pixels.size());
  std::uint32_t word = 0;
  unsigned used = 0;
  auto flush = [&]() {
      for (unsigned shift = 0; shift < 32; shift += 8) {
        out.push_back(static_cast<char>((word >> shift) & 255u));
      }
      word = 0;
      used = 0;
    };
  auto emit = [&](std::uint32_t value) {
      do {
        const auto digit = (value & 7u) | (value >= 8 ? 8u : 0u);
        word |= digit << (28 - 4 * used);
        if (++used == 8) {flush();}
        value >>= 3;
      } while (value);
    };

  int previous = 0;
  for (std::size_t pos = 0; pos < pixels.size();) {
    const auto begin = pos;
    while (pos < pixels.size() && pixels[pos] == 0) {++pos;}
    emit(pos - begin);
    auto end = pos;
    while (end < pixels.size() && pixels[end] != 0) {++end;}
    emit(end - pos);
    while (pos < end) {
      const int value = pixels[pos++];
      const int delta = value - previous;
      emit(delta >= 0 ? 2 * delta : -2 * delta - 1);
      previous = value;
    }
  }
  if (used) {flush();}
  return out;
}
}
