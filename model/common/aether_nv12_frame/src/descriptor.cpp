#include "aether_nv12_frame/descriptor.hpp"

namespace aether_nv12_frame
{
msg::Nv12Frame describe(const Format & f, const Frame & frame)
{
  msg::Nv12Frame d;
  d.camera_id = f.camera_id;
  d.optical_frame = f.optical_frame;
  d.generation = frame.generation;
  d.seq = frame.seq;
  d.stamp_ns = frame.stamp_ns;
  d.slot = frame.slot;
  d.width = f.width;
  d.height = f.height;
  d.y_offset = f.y_offset;
  d.uv_offset = f.uv_offset;
  d.y_pitch = f.y_pitch;
  d.uv_pitch = f.uv_pitch;
  d.fourcc = d.NV12;
  d.layout = d.PITCH_LINEAR;
  d.matrix = static_cast<uint8_t>(f.matrix);
  d.range = static_cast<uint8_t>(f.range);
  return d;
}

std::optional<Frame> claim_frame(Reader & reader, const msg::Nv12Frame & d, int timeout_ms)
{
  const Frame frame{d.generation, d.seq, d.stamp_ns, d.slot};
  if (!reader.connected() || describe(reader.format(), frame) != d) {return {};}
  return reader.acquire(frame, timeout_ms);
}
}  // namespace aether_nv12_frame
