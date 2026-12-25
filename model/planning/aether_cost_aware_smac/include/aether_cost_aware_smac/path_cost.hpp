#pragma once

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <functional>
#include <limits>
#include <optional>

#include <nav2_core/planner_exceptions.hpp>
#include <nav2_costmap_2d/cost_values.hpp>
#include <nav2_costmap_2d/costmap_2d.hpp>
#include <nav_msgs/msg/path.hpp>

namespace aether_cost_aware_smac
{

using Clock = std::chrono::steady_clock;
using Deadline = std::chrono::time_point<Clock, std::chrono::duration<double>>;

inline void checkCancellation(const std::function<bool()> & cancelled)
{
  if (cancelled && cancelled()) {
    throw nav2_core::PlannerCancelled("Smac 2D planning was cancelled");
  }
}

struct PathCost
{
  unsigned char maximum = 0;
  double integrated = 0.0;
};

inline std::optional<PathCost> measurePath(
  const nav_msgs::msg::Path & path, const nav2_costmap_2d::Costmap2D & grid,
  double weight, bool allow_unknown, Deadline deadline, const std::function<bool()> & cancelled)
{
  using namespace nav2_costmap_2d;
  PathCost score;
  const double cell = grid.getResolution();
  const double upper_x = grid.getOriginX() + grid.getSizeInCellsX() * cell;
  const double upper_y = grid.getOriginY() + grid.getSizeInCellsY() * cell;
  auto addCost = [&](unsigned int x, unsigned int y, double length) {
      const auto cost = grid.getCost(x, y);
      if (cost == NO_INFORMATION ? !allow_unknown : cost >= INSCRIBED_INFLATED_OBSTACLE) {
        return false;
      }
      score.maximum = std::max(score.maximum, cost);
      score.integrated += length * (1.0 + weight * cost / MAX_NON_OBSTACLE);
      return true;
    };

  unsigned int start_x = 0, start_y = 0;
  for (std::size_t i = 0; i < path.poses.size(); ++i) {
    checkCancellation(cancelled);
    if (Clock::now() >= deadline) {
      return std::nullopt;
    }

    const auto & end = path.poses[i].pose.position;
    unsigned int end_x, end_y;
    if (!std::isfinite(end.x) || !std::isfinite(end.y) || end.x >= upper_x || end.y >= upper_y ||
      !grid.worldToMap(end.x, end.y, end_x, end_y) || !addCost(end_x, end_y, 0.0))
    {
      return std::nullopt;
    }

    if (i > 0) {
      const auto & start = path.poses[i - 1].pose.position;
      const double dx = end.x - start.x, dy = end.y - start.y;
      const double length = std::hypot(dx, dy);
      const double infinity = std::numeric_limits<double>::infinity();
      const int step_x = (dx > 0.0) - (dx < 0.0), step_y = (dy > 0.0) - (dy < 0.0);
      const double delta_x = step_x ? cell / std::abs(dx) : infinity;
      const double delta_y = step_y ? cell / std::abs(dy) : infinity;
      auto crossing = [cell, infinity](double origin, unsigned int index, double from,
          double displacement, int step) {
          if (!step) {
            return infinity;
          }
          const double boundary = origin + (static_cast<double>(index) + (step > 0)) * cell;
          return std::max(0.0, (boundary - from) / displacement);
        };
      double next_x = crossing(grid.getOriginX(), start_x, start.x, dx, step_x);
      double next_y = crossing(grid.getOriginY(), start_y, start.y, dy, step_y);
      std::int64_t x = start_x, y = start_y;
      double previous = 0.0;

      // Integrate the length inside each grid cell, including segments between path poses.
      while (previous < 1.0) {
        checkCancellation(cancelled);
        const double next = std::min({1.0, next_x, next_y});
        if (Clock::now() >= deadline || x < 0 || y < 0 ||
          x >= grid.getSizeInCellsX() || y >= grid.getSizeInCellsY() ||
          !addCost(static_cast<unsigned int>(x), static_cast<unsigned int>(y),
          length * (next - previous)))
        {
          return std::nullopt;
        }
        if (next_x == next) {
          x += step_x;
          next_x += delta_x;
        }
        if (next_y == next) {
          y += step_y;
          next_y += delta_y;
        }
        previous = next;
      }
    }

    start_x = end_x;
    start_y = end_y;
  }
  return score;
}

inline bool acceptsSmoothing(
  const nav_msgs::msg::Path & raw, const nav_msgs::msg::Path & candidate,
  const nav2_costmap_2d::Costmap2D & grid, double weight, bool allow_unknown,
  Deadline deadline, const std::function<bool()> & cancelled)
{
  if (raw.poses.empty() || raw.poses.size() != candidate.poses.size()) {
    return false;
  }
  const auto baseline = measurePath(raw, grid, weight, allow_unknown, deadline, cancelled);
  if (!baseline) {
    return false;
  }
  const auto smoothed = measurePath(candidate, grid, weight, allow_unknown, deadline, cancelled);
  return smoothed && smoothed->maximum <= baseline->maximum &&
         smoothed->integrated <= baseline->integrated + 1e-6;
}

}  // namespace aether_cost_aware_smac
