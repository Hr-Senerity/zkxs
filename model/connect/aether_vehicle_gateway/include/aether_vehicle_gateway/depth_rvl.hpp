#pragma once

#include <cstddef>
#include <cstdint>
#include <span>
#include <string>

namespace aether_vehicle_gateway
{
// 320x180 worst case fits even with six nibbles per pixel and run lengths.
inline constexpr std::size_t depth_rvl_limit = 192 * 1024;
std::string encode_depth_rvl(std::span<const std::uint16_t> millimeters);
}
