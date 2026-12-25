#pragma once

#include <aether_nv12_frame/cpu.hpp>
#include <opencv2/core.hpp>

#include <cstring>

namespace aether_vision_control
{
// Call create() on the worker's private Mat before claiming the frame. Never
// expose the copy to a detector until CPU access ended and the lease was returned.
template<class View, class Reader, class Consume>
bool consume_luma(cv::Mat & buffer, View & view, Reader & reader,
  const aether_nv12_frame::Frame & frame, Consume consume)
{
  const auto & format = reader.format();
  const auto * y = view.y();
  if (!y || !buffer.isContinuous() || buffer.type() != CV_8UC1 ||
    buffer.cols != static_cast<int>(format.width) || buffer.rows != static_cast<int>(format.height) ||
    format.y_pitch < format.width)
  {
    view.finish();
    reader.disconnect();
    return false;
  }
  for (int row = 0; row < buffer.rows; ++row) {
    std::memcpy(buffer.ptr(row), y + static_cast<size_t>(row) * format.y_pitch, format.width);
  }
  if (!view.finish() || !reader.release(frame)) {
    reader.disconnect();
    return false;
  }
  consume(static_cast<const cv::Mat &>(buffer));
  return true;
}
}  // namespace aether_vision_control
