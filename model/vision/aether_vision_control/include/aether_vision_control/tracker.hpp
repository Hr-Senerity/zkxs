#pragma once

#include "aether_vision_control/marker_geometry.hpp"

#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace aether_vision_control
{
enum class Feature : uint32_t {none = 0, april_tag = 1, qr = 2};

struct Detection
{
  std::string identity;
  Corners corners;
};

class Detector
{
public:
  Detector();
  ~Detector();
  std::vector<Detection> detect(Feature feature, const cv::Mat & mono);

private:
  struct April;
  std::unique_ptr<April> april_;
};

struct Observation
{
  Detection detection;
  MarkerGeometry geometry;
};

struct Motion
{
  double forward{};
  double yaw_rate{};
};

enum class TrackingState {waiting, lost, tracking, blocked, settling, completed};

class Tracker
{
public:
  void reset(Feature feature);
  Motion update(
    const std::vector<Observation> & observed, const Camera & camera, const Mount & mount,
    double distance, bool standstill, int64_t stamp_ns);
  TrackingState state() const {return state_;}
  const std::optional<std::string> & identity() const {return identity_;}

private:
  Feature feature_{Feature::none};
  TrackingState state_{TrackingState::waiting};
  std::optional<std::string> identity_;
  int64_t settling_since_{};
};
}
