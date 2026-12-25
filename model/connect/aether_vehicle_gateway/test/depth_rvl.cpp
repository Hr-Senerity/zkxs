#include "aether_vehicle_gateway/depth_rvl.hpp"

#include <array>
#include <iostream>
#include <stdexcept>
#include <vector>

int main()
{
  using aether_vehicle_gateway::encode_depth_rvl;
  const auto check = [](bool ok) {
      if (!ok) {throw std::runtime_error("RVL vector mismatch");}
    };
  check(encode_depth_rvl({}).empty());
  check(encode_depth_rvl(std::array<std::uint16_t,5>{0,3,2,0,4}) ==
    std::string("\x40\x11\x61\x12",4));
  check(encode_depth_rvl(std::array<std::uint16_t,1>{65535}) ==
    std::string("\xf3\xff\xef\x01",4));
  check(encode_depth_rvl(std::array<std::uint16_t,3>{}) ==
    std::string("\0\0\0\x30",4));
  std::vector<std::uint16_t> pixels(320 * 180);
  for (std::size_t i=0; i<pixels.size(); ++i) {pixels[i] = (i & 1) ? 1 : 65535;}
  const auto packed = encode_depth_rvl(pixels);
  check(packed.size() == 172804 && packed.size() <= aether_vehicle_gateway::depth_rvl_limit);
  pixels.push_back(1);
  check(encode_depth_rvl(pixels).empty());
  std::cout << "PASS RVL runs, extremes, alternating 320x180, oversized input\n";
}
