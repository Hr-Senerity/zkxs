#include "aether_vision_control/tracker.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>

namespace aether_vision_control
{
namespace
{
constexpr double linear_limit = 0.12;
constexpr double yaw_limit = 0.35;
constexpr double distance_tolerance = 0.045;
constexpr double angle_tolerance = 0.075;

double wrap(double angle)
{
  return std::remainder(angle, 2 * std::numbers::pi);
}

Motion keep_in_view(
  Motion desired, double bearing, const Observation & target, const Camera & camera,
  const Mount & mount, bool straight_progress)
{
  const auto margin = [&](Motion motion, double horizon) {
      const double yaw = motion.yaw_rate * horizon;
      const double arc = motion.forward * horizon;
      const double x = std::abs(yaw) < 1e-6 ? arc : arc * std::sin(yaw) / yaw;
      const double y = std::abs(yaw) < 1e-6 ? 0.0 : arc * (1 - std::cos(yaw)) / yaw;
      return projected_margin(target.detection.corners, camera, target.geometry, mount, x, y, yaw);
    };
  const auto current = margin({}, 0);
  if (current < 2) {
    return {};
  }
  const double floor = std::min(10.0, current - 0.25);
  desired.forward *= std::clamp((current - 3) / 25.0, 0.0, 1.0);
  for (const auto candidate : {desired, Motion{desired.forward * 0.35, desired.yaw_rate},
    Motion{straight_progress ? desired.forward : 0, 0},
    Motion{0, desired.yaw_rate}, Motion{0, std::clamp(1.1 * bearing, -yaw_limit, yaw_limit)}})
  {
    if ((candidate.forward != 0 || candidate.yaw_rate != 0) &&
      margin(candidate, 0.25) >= floor && margin(candidate, 0.65) >= floor)
    {
      return candidate;
    }
  }
  return {};
}
}

void Tracker::reset(Feature feature)
{
  feature_ = feature;
  state_ = TrackingState::waiting;
  identity_.reset();
  settling_since_ = 0;
}

Motion Tracker::update(
  const std::vector<Observation> & observed, const Camera & camera, const Mount & mount,
  double distance, bool standstill, int64_t stamp_ns)
{
  if (state_ == TrackingState::completed || feature_ == Feature::none) {
    return {};
  }
  const auto valid = [&](const Observation & value) {
      return value.geometry.source != GeometrySource::invalid &&
        value.geometry.stamp_ns == stamp_ns &&
        (feature_ == Feature::qr ||
        (value.geometry.normal && cv::norm(cv::Vec2d(
          (mount.rotation * *value.geometry.normal)[0],
          (mount.rotation * *value.geometry.normal)[1])) >= 0.4));
    };
  const Observation * target = nullptr;
  int matches = 0;
  for (const auto & item : observed) {
    if ((identity_ && item.detection.identity == *identity_) ||
      (!identity_ && (feature_ == Feature::qr || valid(item))))
    {
      ++matches;
      target = &item;
    }
  }
  if (matches != 1) {
    state_ = identity_ ? TrackingState::lost : TrackingState::waiting;
    settling_since_ = 0;
    return {};
  }
  identity_ = target->detection.identity;
  if (!valid(*target)) {
    state_ = TrackingState::lost;
    settling_since_ = 0;
    return {};
  }
  const auto center = mount.rotation * target->geometry.center + mount.translation;
  if (!(center[0] > 0)) {
    state_ = TrackingState::blocked;
    settling_since_ = 0;
    return {};
  }
  const auto bearing = std::atan2(center[1], center[0]);
  Motion desired;
  bool straight_progress = std::abs(bearing) < 0.35;
  state_ = TrackingState::tracking;
  if (feature_ == Feature::qr) {
    const auto gap = center[0] - distance;
    if (gap < -distance_tolerance) {
      return {};
    }
    desired.yaw_rate = std::abs(bearing) > angle_tolerance ?
      std::clamp(1.15 * bearing, -yaw_limit, yaw_limit) : 0;
    if (gap > distance_tolerance && std::abs(bearing) < 0.85) {
      desired.forward = std::clamp(0.6 * (gap - distance_tolerance), 0.0, linear_limit) *
        std::cos(bearing);
    }
  } else {
    const auto normal = mount.rotation * *target->geometry.normal;
    const auto horizontal = cv::normalize(cv::Vec2d(normal[0], normal[1]));
    const cv::Vec2d goal = cv::Vec2d(center[0], center[1]) + horizontal * distance;
    const auto heading = std::atan2(-horizontal[1], -horizontal[0]);
    const auto remaining = cv::norm(goal);
    const auto inward = -horizontal;
    const auto along = goal.dot(inward);
    const auto across = inward[0] * goal[1] - inward[1] * goal[0];
    const bool at_position =
      std::abs(along) <= distance_tolerance && std::abs(across) <= distance_tolerance;
    straight_progress = goal[0] > 0 && std::abs(std::atan2(goal[1], goal[0])) < 0.4;
    if (at_position && std::abs(heading) <= angle_tolerance)
    {
      state_ = TrackingState::settling;
      if (settling_since_ == 0) {
        settling_since_ = stamp_ns;
      }
      if (standstill && stamp_ns - settling_since_ >= 150000000) {
        state_ = TrackingState::completed;
      }
      return {};
    }
    settling_since_ = 0;
    if (at_position) {
      desired.yaw_rate = std::clamp(1.1 * heading, -yaw_limit, yaw_limit);
    } else if (goal[0] > 0.015) {
      // Correct lateral offset before consuming the remaining forward room to the parking pose.
      const auto direction = wrap(heading + std::atan2(2.2 * across, std::max(0.22, along)));
      desired.forward = std::min(0.55 * remaining, linear_limit) *
        std::max(0.0, std::cos(direction)) *
        std::clamp(1.0 - std::abs(direction) / 0.45, 0.0, 1.0);
      desired.yaw_rate = std::clamp(0.55 * direction, -yaw_limit, yaw_limit);
    } else {
      state_ = TrackingState::blocked;
      return {};
    }
  }
  if (desired.forward == 0 && desired.yaw_rate == 0) {
    return {};
  }
  const auto safe = keep_in_view(desired, bearing, *target, camera, mount, straight_progress);
  if ((desired.forward != 0 || desired.yaw_rate != 0) && safe.forward == 0 && safe.yaw_rate == 0) {
    state_ = TrackingState::blocked;
  }
  return safe;
}
}
