#include <algorithm>
#include <chrono>
#include <cmath>
#include <exception>
#include <functional>
#include <mutex>
#include <limits>
#include <numbers>
#include <optional>
#include <utility>
#include <vector>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav2_core/planner_exceptions.hpp>
#include <nav2_costmap_2d/cost_values.hpp>
#include <nav2_costmap_2d/footprint_collision_checker.hpp>
#include <nav2_smac_planner/smac_planner_lattice.hpp>
#include <nav2_smac_planner/utils.hpp>
#include <nav2_util/geometry_utils.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <tf2/utils.h>

#include "zkxs_cost_aware_smac/path_cost.hpp"

namespace zkxs_cost_aware_smac
{
namespace
{

constexpr double preferred_margin_m = 0.05;

// The extra cost changes route preference in a private search grid. Keep the
// real obstacles, unknown cells and collision thresholds intact.
void addClearanceCost(nav2_costmap_2d::Costmap2D & grid, double radius)
{
  using namespace nav2_costmap_2d;
  const auto width = static_cast<int>(grid.getSizeInCellsX());
  const auto height = static_cast<int>(grid.getSizeInCellsY());
  const auto index = [width](int x, int y) {
      return static_cast<std::size_t>(y) * width + x;
    };
  auto * cells = grid.getCharMap();
  std::vector<float> distance(static_cast<std::size_t>(width) * height);
  std::transform(cells, cells + distance.size(), distance.begin(), [](unsigned char value) {
      return value >= LETHAL_OBSTACLE ? 0.0f : std::numeric_limits<float>::infinity();
    });
  constexpr float diagonal = 1.41421356f;
  // Two chamfer passes give a smooth distance gradient at grid resolution.
  for (const int order : {1, -1}) {
    for (int j = 0; j < height; ++j) {
      const int y = order > 0 ? j : height - 1 - j;
      for (int i = 0; i < width; ++i) {
        const int x = order > 0 ? i : width - 1 - i;
        auto & d = distance[index(x, y)];
        if (i > 0) {
          d = std::min(d, distance[index(x - order, y)] + 1.0f);
        }
        if (j > 0) {
          d = std::min(d, distance[index(x, y - order)] + 1.0f);
          if (i > 0) {
            d = std::min(d, distance[index(x - order, y - order)] + diagonal);
          }
          if (i + 1 < width) {
            d = std::min(d, distance[index(x + order, y - order)] + diagonal);
          }
        }
      }
    }
  }

  constexpr double taper_m = 0.35;
  for (std::size_t i = 0; i < distance.size(); ++i) {
    if (cells[i] < INSCRIBED_INFLATED_OBSTACLE) {
      const double weight = std::clamp(
        (radius + taper_m - distance[i] * grid.getResolution()) / taper_m, 0.0, 1.0);
      const auto cost = static_cast<unsigned char>(252.0 * weight * weight);
      cells[i] = std::max(cells[i], cost);
    }
  }
}

class PreferredSearchScope
{
public:
  PreferredSearchScope(
    nav2_smac_planner::AStarAlgorithm<nav2_smac_planner::NodeLattice> & search,
    nav2_smac_planner::GridCollisionChecker & preferred,
    nav2_smac_planner::GridCollisionChecker & standard)
  : search_(search), standard_(standard), max_iterations_(search.getMaxIterations())
  {
    search_.setCollisionChecker(&preferred);
    search_.getMaxIterations() = std::min(max_iterations_, 90000);
  }

  ~PreferredSearchScope()
  {
    search_.getMaxIterations() = max_iterations_;
    search_.setCollisionChecker(&standard_);
  }

private:
  nav2_smac_planner::AStarAlgorithm<nav2_smac_planner::NodeLattice> & search_;
  nav2_smac_planner::GridCollisionChecker & standard_;
  int max_iterations_;
};

double pathLength(const nav_msgs::msg::Path & path)
{
  double length = 0.0;
  for (std::size_t i = 1; i < path.poses.size(); ++i) {
    const auto & a = path.poses[i - 1].pose.position;
    const auto & b = path.poses[i].pose.position;
    length += std::hypot(b.x - a.x, b.y - a.y);
  }
  return length;
}

}  // namespace

class CostAwareSmacLattice : public nav2_smac_planner::SmacPlannerLattice
{
public:
  nav_msgs::msg::Path createPlan(
    const geometry_msgs::msg::PoseStamped & start,
    const geometry_msgs::msg::PoseStamped & goal,
    std::function<bool()> cancelled) override
  {
    checkCancellation(cancelled);
    {
      std::unique_lock lock(*_costmap->getMutex());
      const auto straight = clearStraightPath(start, goal, cancelled);
      if (!straight.poses.empty()) {
        maneuver_cache_ = ManeuverCache{};
        return straight;
      }
      auto retained = retainedManeuver(start, goal, cancelled);
      if (!retained.poses.empty()) {
        return retained;
      }
      maneuver_cache_ = ManeuverCache{};
    }

    const double distance = std::hypot(
      goal.pose.position.x - start.pose.position.x,
      goal.pose.position.y - start.pose.position.y);
    const bool local_goal = start.header.frame_id == _global_frame &&
      goal.header.frame_id == _global_frame && std::isfinite(distance) && distance <= 5.0;
    nav_msgs::msg::Path ordinary;
    {
      std::lock_guard lock(_mutex);
      std::unique_lock map_lock(*_costmap->getMutex());
      ordinary = planWithClearance(start, goal, cancelled);
    }
    std::exception_ptr planning_failure;
    if (ordinary.poses.empty()) {
      checkCancellation(cancelled);
      try {
        ordinary = SmacPlannerLattice::createPlan(start, goal, cancelled);
      } catch (const nav2_core::StartOccupied &) {
        planning_failure = std::current_exception();
      } catch (const nav2_core::NoValidPathCouldBeFound &) {
        planning_failure = std::current_exception();
      }
    }
    const double ordinary_length = pathLength(ordinary);
    // Keep ordinary tracking when the route is already reasonably direct.
    if (local_goal && (ordinary.poses.empty() ||
      (distance <= 1.0 && ordinary_length > distance + std::max(0.30, 0.50 * distance))))
    {
      std::unique_lock lock(*_costmap->getMutex());
      auto [maneuver, has_via] = checkedManeuver(start, goal, cancelled);
      if (!maneuver.poses.empty() &&
        (ordinary.poses.empty() || pathLength(maneuver) + 0.25 < ordinary_length))
      {
        if (has_via) {
          maneuver_cache_.path = maneuver;
          maneuver_cache_.last_validated = Clock::now();
        }
        return maneuver;
      }
    }
    checkCancellation(cancelled);
    if (planning_failure) {
      std::rethrow_exception(planning_failure);
    }
    return ordinary;
  }

private:
  nav_msgs::msg::Path planWithClearance(
    const geometry_msgs::msg::PoseStamped & start,
    const geometry_msgs::msg::PoseStamped & goal,
    const std::function<bool()> & cancelled)
  {
    using namespace nav2_smac_planner;
    using namespace nav2_costmap_2d;
    const auto started = Clock::now();
    const Deadline deadline = started + std::chrono::duration<double>(
      std::min(0.65, _max_planning_time / 3.0));
    const double resolution = _costmap->getResolution();
    float sx, sy, gx, gy;
    if (resolution <= 0.0 ||
      !std::isfinite(start.pose.position.x) || !std::isfinite(start.pose.position.y) ||
      !std::isfinite(goal.pose.position.x) || !std::isfinite(goal.pose.position.y) ||
      !_costmap->worldToMapContinuous(
        start.pose.position.x, start.pose.position.y, sx, sy) ||
      !_costmap->worldToMapContinuous(goal.pose.position.x, goal.pose.position.y, gx, gy) ||
      (std::floor(sx) == std::floor(gx) && std::floor(sy) == std::floor(gy)))
    {
      return nav_msgs::msg::Path{};
    }

    const double radius = _costmap_ros->getLayeredCostmap()->getCircumscribedRadius() +
      preferred_margin_m + resolution / std::sqrt(2.0);
    if (!std::isfinite(radius) ||
      2.0 * radius / resolution >=
      std::min(_costmap->getSizeInCellsX(), _costmap->getSizeInCellsY()))
    {
      return nav_msgs::msg::Path{};
    }
    Costmap2D preferred(*_costmap);
    addClearanceCost(preferred, radius);
    checkCancellation(cancelled);
    if (Clock::now() >= deadline ||
      preferred.getCost(static_cast<unsigned int>(sx), static_cast<unsigned int>(sy)) >=
      INSCRIBED_INFLATED_OBSTACLE ||
      preferred.getCost(static_cast<unsigned int>(gx), static_cast<unsigned int>(gy)) >=
      INSCRIBED_INFLATED_OBSTACLE)
    {
      RCLCPP_DEBUG(_logger, "Clearance search skipped because the endpoint or budget is unavailable");
      return nav_msgs::msg::Path{};
    }

    GridCollisionChecker checker(_costmap_ros, 72u, _node.lock());
    checker.setCostmap(&preferred);
    checker.setFootprint(
      _costmap_ros->getRobotFootprint(), _costmap_ros->getUseRadius(),
      findCircumscribedCost(_costmap_ros));
    PreferredSearchScope scope(*_a_star, checker, _collision_checker);
    _a_star->setStart(sx, sy, NodeLattice::motion_table.getClosestAngularBin(
        tf2::getYaw(start.pose.orientation)));
    _a_star->setGoal(gx, gy, NodeLattice::motion_table.getClosestAngularBin(
        tf2::getYaw(goal.pose.orientation)));

    NodeLattice::CoordinateVector route;
    int iterations = 0;
    try {
      if (!_a_star->createPath(route, iterations, 0.0, [&] {
          return (cancelled && cancelled()) || Clock::now() >= deadline;
        }))
      {
        RCLCPP_DEBUG(_logger, "Clearance search found no path in %d iterations", iterations);
        return nav_msgs::msg::Path{};
      }
    } catch (const nav2_core::PlannerCancelled &) {
      checkCancellation(cancelled);
      return nav_msgs::msg::Path{};
    } catch (const nav2_core::GoalOccupied &) {
      return nav_msgs::msg::Path{};
    }

    nav_msgs::msg::Path path;
    path.header.frame_id = _global_frame;
    path.header.stamp = _clock->now();
    path.poses.reserve(route.size());
    for (auto i = route.rbegin(); i != route.rend(); ++i) {
      auto & pose = path.poses.emplace_back();
      pose.header = path.header;
      pose.pose = getWorldCoords(i->x, i->y, &preferred);
      pose.pose.orientation = getWorldOrientation(i->theta);
    }
    if (path.poses.empty() || Clock::now() >= deadline) {
      return nav_msgs::msg::Path{};
    }
    const auto footprint = maneuverFootprint();
    const auto clear = [&](const ManeuverPose & pose) {
        checkCancellation(cancelled);
        return Clock::now() < deadline && clearManeuverPose(pose, footprint);
      };
    if (footprint.perimeter.empty() || !clear(maneuverPose(start.pose)) ||
      !sampleManeuver(maneuverPose(start.pose), maneuverPose(path.poses.front().pose), footprint, clear))
    {
      return nav_msgs::msg::Path{};
    }
    for (std::size_t i = 1; i < path.poses.size(); ++i) {
      if (!sampleManeuver(
          maneuverPose(path.poses[i - 1].pose), maneuverPose(path.poses[i].pose), footprint, clear))
      {
        RCLCPP_DEBUG(_logger, "Clearance route did not pass the swept footprint check");
        return nav_msgs::msg::Path{};
      }
    }
    return path;
  }

  struct ManeuverPose
  {
    double x, y, yaw;
  };

  struct ManeuverFootprint
  {
    nav2_costmap_2d::Footprint perimeter;
    double half_x{0.0}, half_y{0.0};
  };

  struct ManeuverCache
  {
    nav_msgs::msg::Path path{};
    Clock::time_point last_validated;
    double progress{0.0};
  };

  ManeuverCache maneuver_cache_;
  static constexpr double sampling_allowance = 0.005;

  static ManeuverPose maneuverPose(const geometry_msgs::msg::Pose & pose)
  {
    return {pose.position.x, pose.position.y, tf2::getYaw(pose.orientation)};
  }

  ManeuverFootprint maneuverFootprint() const
  {
    ManeuverFootprint result;
    result.perimeter = _costmap_ros->getRobotFootprint();
    for (const auto & point : result.perimeter) {
      if (!std::isfinite(point.x) || !std::isfinite(point.y)) {
        return {};
      }
      result.half_x = std::max(result.half_x, std::abs(point.x));
      result.half_y = std::max(result.half_y, std::abs(point.y));
    }
    if (result.half_x <= 0.0 || result.half_y <= 0.0) {
      return {};
    }
    // Match the DWB critic's last-to-first grid edge, including Bresenham ties.
    result.perimeter.push_back(result.perimeter.front());
    return result;
  }

  static double yawDifference(double from, double to)
  {
    return std::remainder(to - from, 2.0 * std::numbers::pi);
  }

  template<typename Visitor>
  static bool sampleManeuver(
    const ManeuverPose & a, const ManeuverPose & b, const ManeuverFootprint & footprint,
    const Visitor & visit)
  {
    const double dx = b.x - a.x, dy = b.y - a.y;
    const double sweep = yawDifference(a.yaw, b.yaw);
    const double step = 2.0 * sampling_allowance;
    const double rotation_step = std::min(
      0.025, step / std::hypot(footprint.half_x, footprint.half_y));
    // Add the two movements to bound the sweep of each corner when checking
    // from the measured pose back to the route.
    const auto count = static_cast<unsigned int>(std::ceil(
      std::hypot(dx, dy) / step + std::abs(sweep) / rotation_step));
    for (unsigned int i = 1; i <= count; ++i) {
      const double t = static_cast<double>(i) / count;
      if (!visit(ManeuverPose{a.x + t * dx, a.y + t * dy, a.yaw + t * sweep})) {
        return false;
      }
    }
    return true;
  }

  bool clearFootprint(const ManeuverPose & pose, double half_x, double half_y) const
  {
    using namespace nav2_costmap_2d;
    unsigned int mx, my, x_min, y_min, x_max, y_max;
    const double c = std::cos(pose.yaw), s = std::sin(pose.yaw);
    const double abs_c = std::abs(c), abs_s = std::abs(s);
    const double extent_x = half_x * abs_c + half_y * abs_s;
    const double extent_y = half_x * abs_s + half_y * abs_c;
    if (!_costmap->worldToMap(pose.x, pose.y, mx, my) ||
      _costmap->getCost(mx, my) >= INSCRIBED_INFLATED_OBSTACLE ||
      !_costmap->worldToMap(pose.x - extent_x, pose.y - extent_y, x_min, y_min) ||
      !_costmap->worldToMap(pose.x + extent_x, pose.y + extent_y, x_max, y_max))
    {
      return false;
    }
    const double cell_projection = 0.5 * _costmap->getResolution() * (abs_c + abs_s);
    for (auto row = y_min; row <= y_max; ++row) {
      for (auto column = x_min; column <= x_max; ++column) {
        if (_costmap->getCost(column, row) < LETHAL_OBSTACLE) {
          continue;
        }
        double x, y;
        _costmap->mapToWorld(column, row, x, y);
        const double dx = x - pose.x, dy = y - pose.y;
        // The grid-aligned bounding box supplies two separating axes. Test the
        // other two in body coordinates, accounting for the whole cell square.
        if (std::abs(c * dx + s * dy) <= half_x + cell_projection &&
          std::abs(-s * dx + c * dy) <= half_y + cell_projection)
        {
          return false;
        }
      }
    }
    return true;
  }

  bool clearManeuverPose(
    const ManeuverPose & pose, const ManeuverFootprint & footprint) const
  {
    nav2_costmap_2d::FootprintCollisionChecker<nav2_costmap_2d::Costmap2D *> raster(_costmap);
    return clearFootprint(
      pose, footprint.half_x + sampling_allowance, footprint.half_y + sampling_allowance) &&
           raster.footprintCostAtPose(pose.x, pose.y, pose.yaw, footprint.perimeter) <
           nav2_costmap_2d::LETHAL_OBSTACLE;
  }

  struct ManeuverMatch
  {
    ManeuverPose pose;
    std::size_t next;
    double progress, error;
  };

  std::optional<ManeuverMatch> matchManeuver(
    const ManeuverPose & from, const ManeuverFootprint & footprint) const
  {
    constexpr double max_position_error = 0.025;
    constexpr double max_yaw_error = 0.075;
    const double turn_radius = std::hypot(footprint.half_x, footprint.half_y);
    const auto & poses = maneuver_cache_.path.poses;
    std::optional<ManeuverMatch> best;
    ManeuverPose a = maneuverPose(poses.front().pose);
    for (std::size_t i = 1; i < poses.size(); ++i) {
      const auto b = maneuverPose(poses[i].pose);
      const double dx = b.x - a.x, dy = b.y - a.y;
      const double length_squared = dx * dx + dy * dy;
      const double sweep = yawDifference(a.yaw, b.yaw);
      double fraction = 0.0;
      if (length_squared > 1e-12) {
        fraction = ((from.x - a.x) * dx + (from.y - a.y) * dy) / length_squared;
      } else if (std::abs(sweep) > 1e-9) {
        fraction = yawDifference(a.yaw, from.yaw) / sweep;
      }
      fraction = std::clamp(fraction, 0.0, 1.0);
      const ManeuverPose projected{
        a.x + fraction * dx, a.y + fraction * dy, a.yaw + fraction * sweep};
      const double position_error = std::hypot(from.x - projected.x, from.y - projected.y);
      const double yaw_error = std::abs(yawDifference(projected.yaw, from.yaw));
      const double error = position_error + turn_radius * yaw_error;
      if (position_error <= max_position_error && yaw_error <= max_yaw_error &&
        (!best || error < best->error))
      {
        best = ManeuverMatch{projected, i, (i - 1) + fraction, error};
      }
      a = b;
    }
    return best;
  }

  nav_msgs::msg::Path retainedManeuver(
    const geometry_msgs::msg::PoseStamped & start,
    const geometry_msgs::msg::PoseStamped & goal,
    const std::function<bool()> & cancelled)
  {
    const auto & old_path = maneuver_cache_.path;
    const auto now = Clock::now();
    if (old_path.poses.size() < 2 || old_path.header.frame_id != _global_frame ||
      start.header.frame_id != _global_frame || goal.header.frame_id != _global_frame ||
      old_path.poses.back().pose != goal.pose ||
      now - maneuver_cache_.last_validated > std::chrono::seconds(5))
    {
      return {};
    }
    const auto from = maneuverPose(start.pose);
    const auto footprint = maneuverFootprint();
    if (!std::isfinite(from.x) || !std::isfinite(from.y) || !std::isfinite(from.yaw) ||
      footprint.perimeter.empty())
    {
      return {};
    }
    const auto match = matchManeuver(from, footprint);
    // Ignore small projection changes from localization jitter, but do not
    // reuse a route after returning to an earlier portion of it.
    if (!match || match->progress + 3.0 < maneuver_cache_.progress) {
      return {};
    }
    const auto deadline = now + std::chrono::milliseconds(60);
    const auto clear = [&](const ManeuverPose & pose) {
        checkCancellation(cancelled);
        return Clock::now() < deadline && clearManeuverPose(pose, footprint);
      };
    if (!clear(from) || !sampleManeuver(from, match->pose, footprint, clear)) {
      return {};
    }
    auto previous = match->pose;
    for (std::size_t i = match->next; i < old_path.poses.size(); ++i) {
      const auto next = maneuverPose(old_path.poses[i].pose);
      if (!sampleManeuver(previous, next, footprint, clear)) {
        return {};
      }
      previous = next;
    }
    checkCancellation(cancelled);
    maneuver_cache_.last_validated = Clock::now();
    maneuver_cache_.progress = std::max(maneuver_cache_.progress, match->progress);
    // HotDWB uses the full phase sequence to recognize an unchanged plan.
    // Keep its endpoints while revalidating only the remaining geometry.
    auto result = old_path;
    result.header.stamp = _clock->now();
    for (auto & pose : result.poses) {
      pose.header = result.header;
    }
    return result;
  }

  struct ShortRoute
  {
    nav_msgs::msg::Path path{};
    bool has_via{false};
  };

  ShortRoute checkedManeuver(
    const geometry_msgs::msg::PoseStamped & start,
    const geometry_msgs::msg::PoseStamped & goal,
    const std::function<bool()> & cancelled) const
  {
    const auto from = maneuverPose(start.pose);
    const auto to = maneuverPose(goal.pose);
    const double distance = std::hypot(to.x - from.x, to.y - from.y);
    const double resolution = _costmap->getResolution();
    if (!std::isfinite(distance) || !std::isfinite(from.yaw) || !std::isfinite(to.yaw) ||
      resolution <= 0.0 || distance < resolution || distance > 5.0)
    {
      return {};
    }

    const auto footprint = maneuverFootprint();
    if (footprint.perimeter.empty()) {
      return {};
    }

    const auto deadline = Clock::now() + std::chrono::milliseconds(60);
    const auto clear = [&](const ManeuverPose & pose) {
        checkCancellation(cancelled);
        return Clock::now() < deadline && clearManeuverPose(pose, footprint);
      };
    if (!clear(from) || !clear(to)) {
      return {};
    }
    const auto sample = [&](const ManeuverPose & a, const ManeuverPose & b, const auto & visit) {
        return sampleManeuver(a, b, footprint, visit);
      };

    const double bearing = std::atan2(to.y - from.y, to.x - from.x);
    const ManeuverPose start_aligned{from.x, from.y, bearing};
    const ManeuverPose goal_aligned{to.x, to.y, bearing};
    std::vector<ManeuverPose> route;
    if (sample(from, start_aligned, clear) && sample(start_aligned, goal_aligned, clear) &&
      sample(goal_aligned, to, clear))
    {
      route = {from, start_aligned, goal_aligned, to};
    } else if (distance <= 1.0) {
      const double max_length = std::min(1.25, distance + 0.50);
      constexpr double preferred_exit_length = 0.25;
      constexpr double max_clearance_bonus = 0.14;
      double best_score = std::numeric_limits<double>::infinity();
      const double via_step = std::max(0.02, resolution / 2.0);
      // Try forward headings on either side of the current heading, up to 60°.
      for (int ray = 0; ray <= 24 && Clock::now() < deadline; ++ray) {
        const int offset = (ray % 2 ? -1 : 1) * ((ray + 1) / 2);
        const double heading = from.yaw + offset * (std::numbers::pi / 36.0);
        const ManeuverPose aligned{from.x, from.y, heading};
        if (!sample(from, aligned, clear)) {
          continue;
        }
        ManeuverPose previous = aligned;
        for (double leg = via_step; leg <= 0.60 && leg < max_length; leg += via_step) {
          const ManeuverPose via{from.x + leg * std::cos(heading),
            from.y + leg * std::sin(heading), heading};
          // Along this ray, every farther waypoint uses the same safe prefix.
          if (!sample(previous, via, clear)) {
            break;
          }
          previous = via;
          const double remaining = std::hypot(to.x - via.x, to.y - via.y);
          const double length = leg + remaining;
          // A useful escape moves the body into space where it can turn
          // toward the original goal. Keep narrow but legal exits eligible.
          const double short_exit_cost = leg < preferred_exit_length ? 0.08 : 0.0;
          if (remaining < resolution || length >= max_length ||
            length + short_exit_cost - max_clearance_bonus >= best_score)
          {
            continue;
          }
          const double next_heading = std::atan2(to.y - via.y, to.x - via.x);
          const ManeuverPose via_aligned{via.x, via.y, next_heading};
          const ManeuverPose arrival{to.x, to.y, next_heading};
          if (sample(via, via_aligned, clear) && sample(via_aligned, arrival, clear) &&
            sample(arrival, to, clear))
          {
            // Score both headings at the exit. Between them the original
            // padded swept-footprint test above still applies.
            const auto turn_clearance = [&](double margin) {
                const double half_x = footprint.half_x + sampling_allowance + margin;
                const double half_y = footprint.half_y + sampling_allowance + margin;
                return clearFootprint(via, half_x, half_y) &&
                  clearFootprint(via_aligned, half_x, half_y);
              };
            const double clearance_bonus =
              turn_clearance(0.05) ? max_clearance_bonus : turn_clearance(0.025) ? 0.07 : 0.0;
            const double score = length + short_exit_cost - clearance_bonus;
            if (score < best_score) {
              best_score = score;
              route = {from, aligned, via, via_aligned, arrival, to};
            }
          }
        }
      }
    }

    nav_msgs::msg::Path path;
    if (route.empty()) {
      return {};
    }
    path.header.frame_id = _global_frame;
    path.header.stamp = _clock->now();
    const auto append = [&](const ManeuverPose & point) {
        auto & pose = path.poses.emplace_back();
        pose.header = path.header;
        pose.pose.position.x = point.x;
        pose.pose.position.y = point.y;
        pose.pose.orientation = nav2_util::geometry_utils::orientationAroundZAxis(point.yaw);
        return true;
      };
    append(route.front());
    for (std::size_t i = 1; i < route.size(); ++i) {
      sample(route[i - 1], route[i], append);
    }
    path.poses.back().pose = goal.pose;
    checkCancellation(cancelled);
    return {std::move(path), route.size() == 6};
  }

  bool clearAround(double x, double y, double radius) const
  {
    unsigned int mx, my, x_min, y_min, x_max, y_max;
    if (!_costmap->worldToMap(x, y, mx, my) ||
      _costmap->getCost(mx, my) != nav2_costmap_2d::FREE_SPACE ||
      !_costmap->worldToMap(x - radius, y - radius, x_min, y_min) ||
      !_costmap->worldToMap(x + radius, y + radius, x_max, y_max))
    {
      return false;
    }
    for (auto row = y_min; row <= y_max; ++row) {
      for (auto column = x_min; column <= x_max; ++column) {
        if (_costmap->getCost(column, row) < nav2_costmap_2d::LETHAL_OBSTACLE) {
          continue;
        }
        double cell_x, cell_y;
        _costmap->mapToWorld(column, row, cell_x, cell_y);
        if (std::hypot(cell_x - x, cell_y - y) <= radius) {
          return false;
        }
      }
    }
    return true;
  }

  nav_msgs::msg::Path clearStraightPath(
    const geometry_msgs::msg::PoseStamped & start,
    const geometry_msgs::msg::PoseStamped & goal,
    const std::function<bool()> & cancelled) const
  {
    const double dx = goal.pose.position.x - start.pose.position.x;
    const double dy = goal.pose.position.y - start.pose.position.y;
    const double distance = std::hypot(dx, dy);
    const double resolution = _costmap->getResolution();
    // Keep short-corridor validation bounded. Lattice handles all other requests.
    constexpr double max_direct_distance = 2.0;
    if (resolution <= 0.0 || !std::isfinite(distance) ||
      distance < resolution || distance > max_direct_distance)
    {
      return nav_msgs::msg::Path{};
    }

    const auto segments = static_cast<unsigned int>(std::ceil(2.0 * distance / resolution));
    const double step = distance / segments;
    // Include the padded footprint at every yaw, the grid cell corners and the space
    // between samples. A lethal or unknown cell in that envelope requires a Lattice search.
    const double radius = _costmap_ros->getLayeredCostmap()->getCircumscribedRadius() +
      preferred_margin_m + resolution / std::sqrt(2.0) + step / 2.0;
    for (unsigned int i = 0; i <= segments; ++i) {
      checkCancellation(cancelled);
      const double fraction = static_cast<double>(i) / segments;
      if (!clearAround(
          start.pose.position.x + fraction * dx, start.pose.position.y + fraction * dy, radius))
      {
        return nav_msgs::msg::Path{};
      }
    }

    nav_msgs::msg::Path path;
    path.header.frame_id = _global_frame;
    path.header.stamp = _clock->now();
    const double heading = std::atan2(dy, dx);
    auto append = [&](double x, double y, double yaw) {
        geometry_msgs::msg::PoseStamped pose;
        pose.header = path.header;
        pose.pose.position.x = x;
        pose.pose.position.y = y;
        pose.pose.orientation = nav2_util::geometry_utils::orientationAroundZAxis(yaw);
        path.poses.push_back(pose);
      };
    auto rotate = [&](double x, double y, double from, double to) {
        const double angle = std::remainder(to - from, 2.0 * std::numbers::pi);
        const auto steps = static_cast<unsigned int>(
          std::ceil(std::abs(angle) / (std::numbers::pi / 12.0)));
        for (unsigned int i = 1; i <= steps; ++i) {
          append(x, y, from + angle * i / steps);
        }
      };
    const double start_yaw = tf2::getYaw(start.pose.orientation);
    const double goal_yaw = tf2::getYaw(goal.pose.orientation);
    append(start.pose.position.x, start.pose.position.y, start_yaw);
    rotate(start.pose.position.x, start.pose.position.y, start_yaw, heading);
    for (unsigned int i = 1; i <= segments; ++i) {
      const double fraction = static_cast<double>(i) / segments;
      append(start.pose.position.x + fraction * dx, start.pose.position.y + fraction * dy, heading);
    }
    rotate(goal.pose.position.x, goal.pose.position.y, heading, goal_yaw);
    path.poses.back().pose = goal.pose;
    checkCancellation(cancelled);
    return path;
  }
};

}  // namespace zkxs_cost_aware_smac

PLUGINLIB_EXPORT_CLASS(zkxs_cost_aware_smac::CostAwareSmacLattice, nav2_core::GlobalPlanner)
