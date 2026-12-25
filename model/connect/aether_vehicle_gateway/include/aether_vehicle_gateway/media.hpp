#pragma once

#include <memory>
#include <string>
#include <nlohmann/json.hpp>

namespace aether_vehicle_gateway
{
class RosAdapter;
using Json = nlohmann::json;

class VehicleMedia
{
public:
  struct Frame
  {
    Json header;
    std::string payload;
    std::uint64_t sequence;
    std::uint64_t encoder{}, au_seq{};
    bool keyframe{};
  };
  explicit VehicleMedia(RosAdapter & ros);
  ~VehicleMedia();
  Json profiles() const;
  void retain(std::size_t stream, bool recognition = false);
  void release(std::size_t stream, bool recognition = false);
  std::shared_ptr<const Frame> frame(std::size_t stream) const;
  void request_idr();
  void pause_video(bool paused) const;
  std::uint64_t live_reader() const;
  std::string video_error() const;
  Json recognition(const Json & header, const std::string & vehicle) const;

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
}
