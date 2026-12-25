#pragma once

#include "aether_vehicle_gateway/depth_rvl.hpp"

#include <nlohmann/json.hpp>

#include <cstddef>
#include <string>

namespace aether_vehicle_gateway
{
inline constexpr std::size_t cloud_preview_limit = 25600;
inline constexpr char cloud_preview_topic[] = "/lidar/points_filtered";

// Stream slots are fixed; removing a profile changes only its index in the wire list.
struct MediaProfiles
{
  bool video;
  bool depth;
  bool cloud;

  template<typename Read>
  static MediaProfiles from_parameters(Read read, bool hevc_built)
  {
    const bool enabled = read("enable_media_preview", false);
    const bool nv12 = read("enable_nv12_preview", true);
    const bool depth = read("enable_depth_preview", true);
    const bool cloud = read("enable_cloud_preview", true);
    return {enabled && nv12 && hevc_built, enabled && depth, enabled && cloud};
  }

  bool permits(std::size_t slot) const
  {
    return (slot == 0 && video) || (slot == 1 && depth) || (slot == 2 && cloud);
  }

  nlohmann::json describe(const std::string & topic) const
  {
    auto profiles = nlohmann::json::array();
    if (depth) {
      profiles.push_back({{"stream_id","front_depth"},{"source","front_camera"},{"stream","depth"},
        {"encoding","rvl_depth_mm"},{"profile","depth_low"},{"max_fps",10},{"max_width_px",320},
        {"max_height_px",180},{"max_frame_bytes",depth_rvl_limit}});
    }
    if (cloud) {
      const auto kind = topic == cloud_preview_topic ? "filtered" :
        topic == "/lidar/points_raw" ? "raw" : "custom";
      // V1 client identifiers are stable across lidar models and remaps.
      profiles.push_back({{"stream_id","lidar_preview"},{"source","lidar"},{"stream","cloud"},
        {"encoding","xyz_i16le_zstd"},{"source_topic",topic},{"source_kind",kind},
        {"profile","cloud_low"},{"max_fps",10},{"max_points",4096},{"max_frame_bytes",cloud_preview_limit}});
    }
    if (video) {
      for (const auto * name : {"rgb_hevc","recognition_hevc"}) {
        profiles.push_back({{"stream_id","front_rgb"},{"source","front_camera"},{"stream","rgb"},
          {"encoding","hevc_annex_b"},{"profile",name},{"max_fps",30},{"max_width_px",1280},
          {"max_height_px",720},{"max_frame_bytes",1048576},{"bitrate_bps",4000000},{"idr_interval",30}});
      }
    }
    return profiles;
  }
};
}  // namespace aether_vehicle_gateway
