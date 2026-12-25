#pragma once

#include <algorithm>
#include <cmath>

namespace aether_dwb_hot::retreat
{
// Shared by the guarded plugins and the controller_server navigation outlet.
constexpr double straight_ceiling = 0.06;
constexpr double ceiling = 0.12;  // ArcRetreat
constexpr double decel = 0.30;  // ArcRetreat.ax_max, positive when braking in reverse
constexpr double delay = 0.50;  // Allow for perception and command latency.

inline double stopDistance(double speed)
{
  return delay * speed + speed * speed / (2. * decel);
}

inline double speedLimit(double remaining)
{
  if (!std::isfinite(remaining) || remaining <= 0.) {return 0.;}
  const double k = delay * decel;
  const double limit = std::sqrt(k * k + 2. * decel * remaining) - k;
  return std::min(ceiling, limit);
}

// Both controllers ramp from measured speed. Never spend more than the
// remaining distance on command latency and braking.
inline double commandLimit(double remaining, double measured, double period)
{
  if (!std::isfinite(measured) || !std::isfinite(period) || period <= 0.) {return 0.;}
  return std::min(speedLimit(remaining), std::max(0., measured) + decel * period);
}
}  // namespace aether_dwb_hot::retreat
