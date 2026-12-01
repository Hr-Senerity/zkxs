#pragma once

#include <memory>
#include <string>
#include <nlohmann/json.hpp>

namespace zkxs_vehicle_gateway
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
  };
  explicit VehicleMedia(RosAdapter & ros);
  ~VehicleMedia();
  Json profiles() const;
  void retain(std::size_t stream);
  void release(std::size_t stream);
  std::shared_ptr<const Frame> frame(std::size_t stream) const;
  std::string active_rgb_preview_topic() const;

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
}
