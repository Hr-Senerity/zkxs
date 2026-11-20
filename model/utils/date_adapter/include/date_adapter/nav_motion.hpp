#pragma once

#include <algorithm>
#include <deque>
#include <stdexcept>

#include <Eigen/Geometry>

namespace date_adapter
{

using Vec = Eigen::Vector3d;
using Quat = Eigen::Quaterniond;

struct Gyro
{
  double t;
  Vec w;
  Quat q;
};

struct Pose
{
  double t;
  Vec p;
  Quat q;
};

inline Quat integrate_rotation(const Quat & q, const Vec & before, const Vec & after, double dt)
{
  const Vec rotation = 0.5 * (before + after) * dt;
  const double angle = rotation.norm();
  return (q * (angle > 1e-12 ?
         Quat(Eigen::AngleAxisd(angle, rotation / angle)) : Quat::Identity())).normalized();
}

inline Quat gyro_at(const std::deque<Gyro> & history, double t)
{
  if (history.size() < 2 || t < history.front().t - 1e-6 || t > history.back().t + 1e-6) {
    throw std::runtime_error("gyro coverage missing");
  }
  const auto after = std::lower_bound(
    history.begin(), history.end(), t, [](const Gyro & sample, double time) {
      return sample.t < time;
    });
  if (after == history.begin()) {
    return after->q;
  }
  if (after == history.end()) {
    return history.back().q;
  }
  const auto before = std::prev(after);
  return before->q.slerp(std::clamp((t - before->t) / (after->t - before->t), 0.0, 1.0), after->q);
}

inline Pose interpolate_pose(const Pose & first, const Pose & last, double t)
{
  const double fraction = (t - first.t) / std::max(last.t - first.t, 1e-9);
  return {t, (1.0 - fraction) * first.p + fraction * last.p, first.q.slerp(fraction, last.q)};
}

inline Vec point_in_reference(const Vec & point, const Pose & sample, const Pose & reference)
{
  return reference.q.conjugate() * (sample.q * point + (sample.p - reference.p));
}

}  // namespace date_adapter
