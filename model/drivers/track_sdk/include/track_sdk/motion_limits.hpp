#pragma once

#include <optional>

namespace track_sdk
{
struct SerialVelocity
{
  float forward, yaw;
};

class MotionLimits
{
public:
  MotionLimits(double forward, double reverse, double yaw, double rpm, double radius, double track);
  std::optional<SerialVelocity> apply(double forward, double yaw) const;

private:
  double forward_, reverse_, yaw_, wheel_speed_, half_track_;
};
}  // namespace track_sdk
