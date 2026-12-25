#pragma once

#include <cstdint>
#include <memory>
#include <string>

#include <aether_nv12_frame/pool.hpp>

namespace aether_vehicle_gateway
{
// One encoder per connected reader, shared by all viewers of this stream.
// Construct, use and destroy on the media worker. Reader must outlive the encoder.
class NvencH265 final
{
public:
  struct Config {
    uint32_t bitrate_bps{4000000};
    uint32_t fps{30};
    uint32_t idr_interval{30};
    uint32_t timeout_ms{250};
  };

  struct AccessUnit {
    aether_nv12_frame::Frame source;
    std::string camera_id;
    int64_t pts_us{};  // Monotonic within this stream. source.stamp_ns remains unchanged.
    bool keyframe{};   // Annex B with VPS, SPS, PPS and IDR in this access unit.
    std::string annex_b;
    uint64_t sequence{};  // au_seq, starts at one per encoder. Independent of source.seq.
  };

  explicit NvencH265(aether_nv12_frame::Reader & reader, Config config);
  ~NvencH265();

  // Takes ownership of a fresh acquire() from this reader. Do not release it again.
  // On failure throws, disconnects the reader and retires this encoder. Reconnect
  // and construct a new instance before acquiring any more frames.
  AccessUnit encode(const aether_nv12_frame::Frame & frame, bool request_idr = false);

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
}  // namespace aether_vehicle_gateway
