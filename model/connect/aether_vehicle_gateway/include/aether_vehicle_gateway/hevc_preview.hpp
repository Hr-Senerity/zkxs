#pragma once

#include "aether_vehicle_gateway/media.hpp"

#include <condition_variable>
#include <mutex>
#include <thread>

namespace aether_vehicle_gateway
{
class HevcPreview
{
public:
  explicit HevcPreview(RosAdapter & node);
  ~HevcPreview();
  void subscribe(bool recognition);
  void unsubscribe(bool recognition);
  void request_idr();
  void pause(bool paused);
  std::shared_ptr<const VehicleMedia::Frame> frame() const;
  std::string error() const;
  Json recognition(const Json & header, const std::string & vehicle) const;

private:
  struct Input;
  void run(std::stop_token stop);
  RosAdapter & ros_;
  const std::string path_;
  mutable std::mutex mutex_;
  std::condition_variable_any wake_;
  unsigned refs_{}, recognition_refs_{};
  std::uint64_t epoch_{}, sequence_{}, encoder_{};
  bool idr_{}, paused_{};
  std::string error_{"SOURCE_LOST"};
  std::shared_ptr<Input> input_;
  std::shared_ptr<const VehicleMedia::Frame> latest_;
  std::jthread thread_;
};
}
