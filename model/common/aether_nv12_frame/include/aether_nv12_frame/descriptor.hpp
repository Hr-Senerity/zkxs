#pragma once

#include "aether_nv12_frame/msg/nv12_frame.hpp"
#include "aether_nv12_frame/pool.hpp"

namespace aether_nv12_frame
{
constexpr char frame_topic[] = "/camera/color/nv12/frame";
msg::Nv12Frame describe(const Format & format, const Frame & frame);
std::optional<Frame> claim_frame(Reader & reader, const msg::Nv12Frame & descriptor,
  int timeout_ms = 100);
}  // namespace aether_nv12_frame
