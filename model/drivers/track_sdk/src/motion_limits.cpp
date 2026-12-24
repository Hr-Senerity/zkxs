#include "track_sdk/motion_limits.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>
#include <stdexcept>

namespace track_sdk
{
MotionLimits::MotionLimits(
  double forward, double reverse, double yaw, double rpm, double radius, double track)
: forward_(forward), reverse_(reverse), yaw_(yaw),
  wheel_speed_(rpm * (2.0 * std::numbers::pi / 60.0) * radius), half_track_(track / 2.0)
{
  for (double value : {forward, reverse, yaw, rpm, radius, track, wheel_speed_, half_track_}) {
    if (!std::isfinite(value) || value <= 0.0) {
      throw std::invalid_argument("Track geometry and speed limits must be finite and positive");
    }
  }
  if (forward > 1.0 || reverse > 0.60 || yaw > 2.0 || rpm > 450.0) {
    throw std::invalid_argument("Motion limits exceed track hardware limits");
  }
}

std::optional<SerialVelocity> MotionLimits::apply(double forward, double yaw) const
{
  if (!std::isfinite(forward) || !std::isfinite(yaw)) {
    return std::nullopt;
  }
  // Normalize first so even finite DBL_MAX requests cannot overflow v +/- w * track/2.
  const double peak = std::max({1.0, std::abs(forward), std::abs(yaw)});
  const double v = forward / peak, w = yaw / peak;
  const double axis = forward < 0.0 ? reverse_ : forward_;
  const double demand = std::max({
    std::abs(v) / axis, std::abs(w) / yaw_,
    (std::abs(v) + half_track_ * std::abs(w)) / wheel_speed_});
  if (demand > 1.0 / peak) {
    forward = v / demand;
    yaw = w / demand;
  }

  // track transmits floats. Round inward only when nearest rounding crosses a boundary.
  float x = static_cast<float>(forward), z = static_cast<float>(yaw);
  if (std::abs(x) > axis || std::abs(z) > yaw_ ||
    std::abs(x) + half_track_ * std::abs(z) > wheel_speed_)
  {
    x = std::nextafter(x, 0.0f);
    z = std::nextafter(z, 0.0f);
  }
  return SerialVelocity{x, z};
}
}  // namespace track_sdk
