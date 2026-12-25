#pragma once

#include "aether_dwb_hot/retreat_limits.hpp"
#include <chrono>
#include <memory>
#include <mutex>

namespace aether_mppi_planner
{
namespace retreat = aether_dwb_hot::retreat;

// Limit the time extrapolation of angular velocity near standstill.
// The divisor is independent of the commanded reverse speed ceiling.
inline double sweepTime(double reach, double speed)
{
  constexpr double projection_speed_floor = 0.06;
  return reach / std::max(speed, projection_speed_floor);
}

// Nav2 resets all controllers between FollowPath actions. Pass a single
// short-lived stop position to the next plan on the same costmap only.
class ShortExit
{
  using Clock = std::chrono::steady_clock;
  inline static std::mutex mutex_;
  inline static std::weak_ptr<void> map_;
  inline static Clock::time_point stamp_;
  inline static double x_, y_;
public:
  static void stopped(const std::shared_ptr<void> & map, double x, double y)
  {
    std::lock_guard lock(mutex_);
    map_ = map;
    stamp_ = Clock::now();
    x_ = x;
    y_ = y;
  }
  static bool consume(const std::shared_ptr<void> & map, double x, double y)
  {
    std::lock_guard lock(mutex_);
    if (!map || map_.lock() != map) {return false;}
    map_.reset();
    return Clock::now() - stamp_ < std::chrono::seconds(2) && std::hypot(x - x_, y - y_) < .03;
  }
};
}  // namespace aether_mppi_planner
