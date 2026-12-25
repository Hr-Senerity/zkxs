#pragma once

#include <algorithm>
#include <cmath>
#include <limits>
#include <optional>
#include <numbers>
#include <vector>
#include <nav2_core/controller_exceptions.hpp>
#include <nav_msgs/msg/path.hpp>

namespace aether_mppi_planner
{
class OrderedPath
{
  using Point = geometry_msgs::msg::Point;
  using Path = nav_msgs::msg::Path;
  static double distance(const Point & a, const Point & b)
  {
    return std::hypot(a.x - b.x, a.y - b.y);
  }

public:
  // True only for a timestamp refresh of the current, unfinished path.
  bool set(const Path & path)
  {
    if (path.poses.empty() || path.header.frame_id.empty()) {
      throw nav2_core::InvalidPath("Missing Track path or frame");
    }
    // A revalidated maneuver is sent again with fresh timestamps and the
    // original first pose. Keep the active arc so the tracking window cannot jump
    // behind the robot. TrackMppi::reset clears this state between actions.
    if (!arc_.empty() && remaining() > 0. &&
      path.header.frame_id == plan_.header.frame_id &&
      std::equal(path.poses.begin(), path.poses.end(), plan_.poses.begin(), plan_.poses.end(),
        [](const auto & a, const auto & b) {
          return a.header.frame_id == b.header.frame_id && a.pose == b.pose;
        }))
    {
      plan_ = path;
      return true;
    }
    plan_ = path;
    arc_.assign(path.poses.size(), 0.);
    for (std::size_t i = 0; i < arc_.size(); ++i) {
      const auto & p = point(i);
      if (!std::isfinite(p.x) || !std::isfinite(p.y)) {
        throw nav2_core::InvalidPath("Non-finite path point");
      }
      if (i) {
        arc_[i] = arc_[i - 1] + distance(point(i - 1), p);
        if (!std::isfinite(arc_[i])) {
          throw nav2_core::InvalidPath("Invalid path length");
        }
      }
    }
    segment_ = 0;
    progress_ = 0.;
    anchor_ = point(0);
    credit_ = 0.04;
    return false;
  }

  // The arc-length projection in window() skips repeated positions.
  // Preserve a deliberate in-place rotation before the first forward leg.
  std::optional<double> initialPivot(double * signed_turn = nullptr) const
  {
    if (arc_.size() < 4 || arc_.back() < .10) {return {};}
    const auto yaw = [&](std::size_t i) {
        const auto & q = plan_.poses[i].pose.orientation;
        if (!(std::abs(std::hypot(q.z, q.w) - 1.) < .001 &&
          std::abs(q.x) + std::abs(q.y) < .001)) {return std::numeric_limits<double>::quiet_NaN();}
        return 2. * std::atan2(q.z, q.w);
      };
    const auto wrap = [](double angle) {return std::remainder(angle, 2. * std::numbers::pi);};
    double rotation = 0.;
    std::size_t i = 1;
    for (; i < arc_.size() && arc_[i] < .001; ++i) {
      const double step = wrap(yaw(i) - yaw(i - 1));
      if (!std::isfinite(step) || std::abs(step) > .36 || step * rotation < -1.e-5) {return {};}
      rotation += step;
    }
    if (i < 3 || i == arc_.size() || std::abs(rotation) < .15 || std::abs(rotation) > std::numbers::pi + 1.e-6) {
      return {};
    }
    const double heading = std::atan2(point(i).y - point(0).y, point(i).x - point(0).x);
    const double turn = yaw(i - 1);
    if (std::abs(wrap(heading - turn)) > .20) {return {};}
    if (signed_turn) {*signed_turn = rotation;}
    return wrap(turn);
  }

  double remaining() const {return arc_.back() - progress_;}

  Path window(const geometry_msgs::msg::PoseStamped & pose)
  {
    if (arc_.empty() || pose.header.frame_id != plan_.header.frame_id) {
      throw nav2_core::ControllerTFError("Track expects path and controller pose in the same frame");
    }
    const auto & robot = pose.pose.position;
    const double motion = distance(robot, anchor_);
    if (!std::isfinite(motion)) {
      throw nav2_core::ControllerTFError("Invalid robot pose");
    }
    // Bound projection by travelled distance, not by the number of controller ticks.
    // A stationary robot at a crossing must never consume the rest of the loop.
    if (motion >= 0.005) {
      credit_ = std::min(0.20, credit_ + 1.6 * motion);
      anchor_ = robot;
    }
    double best = std::numeric_limits<double>::infinity();
    double next = progress_;
    for (std::size_t i = segment_; i + 1 < arc_.size() && arc_[i] <= progress_ + credit_; ++i) {
      const auto & a = point(i);
      const auto & b = point(i + 1);
      const double len = arc_[i + 1] - arc_[i];
      if (len < 1e-8) {continue;}
      const double dx = (b.x - a.x) / len, dy = (b.y - a.y) / len;
      const double along = std::clamp((robot.x - a.x) * dx + (robot.y - a.y) * dy, 0., len);
      const double s = arc_[i] + along;
      const double error = std::hypot(robot.x - a.x - along * dx, robot.y - a.y - along * dy);
      if (s >= progress_ && s <= progress_ + credit_ && error <= 0.20 && error < best) {
        next = s;
        best = error;
      }
    }
    credit_ = std::max(0., credit_ - (next - progress_));
    progress_ = next;
    while (segment_ + 1 < arc_.size() && arc_[segment_ + 1] <= progress_ + 1e-8) {
      ++segment_;
    }
    Path out;
    out.header = plan_.header;
    auto head = plan_.poses[segment_];
    if (segment_ + 1 < arc_.size()) {
      const auto & a = point(segment_);
      const auto & b = point(segment_ + 1);
      const double t = (progress_ - arc_[segment_]) / (arc_[segment_ + 1] - arc_[segment_]);
      head.pose.position.x = std::lerp(a.x, b.x, t);
      head.pose.position.y = std::lerp(a.y, b.y, t);
    }
    out.poses.push_back(head);
    for (std::size_t i = segment_ + 1; i < arc_.size(); ++i) {
      // Densify only the active segment of a sparse route.
      const auto a = out.poses.back().pose.position;
      const auto & b = point(i);
      const double len = distance(a, b);
      const double begin = std::max(progress_, arc_[i - 1]);
      const double span = std::min(len, progress_ + 0.85 - begin);
      const int pieces = std::max(1, static_cast<int>(std::ceil(span / 0.10)));
      for (int j = 1; j <= pieces; ++j) {
        auto sample = plan_.poses[i];
        if (len > 0. && (j < pieces || span < len)) {
          const double t = span * j / (len * pieces);
          sample.pose.position.x = std::lerp(a.x, b.x, t);
          sample.pose.position.y = std::lerp(a.y, b.y, t);
        }
        out.poses.push_back(sample);
      }
      if (arc_[i] >= progress_ + 0.85) {break;}
    }
    return out;
  }

private:
  const Point & point(std::size_t i) const {return plan_.poses[i].pose.position;}
  Path plan_;
  std::vector<double> arc_;
  std::size_t segment_{0};
  Point anchor_;
  double progress_{0.}, credit_{0.};
};
}
