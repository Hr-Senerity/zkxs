#pragma once

#include <opencv2/core.hpp>

#include <cstdint>
#include <span>

namespace aether_vision_control
{
// Reject invalid input or a mismatch with the matching CameraInfo before allocating pixels.
cv::Mat decode_gray_jpeg(std::span<const uint8_t> data, cv::Size expected);
}  // namespace aether_vision_control
