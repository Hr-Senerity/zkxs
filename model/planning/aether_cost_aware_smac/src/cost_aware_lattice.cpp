#include "aether_cost_aware_smac/retreat_window.hpp"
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

#include "aether_cost_aware_smac/path_cost.hpp"

namespace aether_cost_aware_smac
{
namespace
{

constexpr double preferred_margin_m = 0.05;
// Match HotDwbLocalPlanner::maneuverPhases. Longer routes use normal Lattice tracking.
constexpr double max_exit_distance = 2.0;
constexpr double max_exit_length = 2.5;
constexpr double exit_margin = 0.10;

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
  friend class ReverseExit;
public:
  nav_msgs::msg::Path createPlan(
    const geometry_msgs::msg::PoseStamped & start,
    const geometry_msgs::msg::PoseStamped & goal,
    std::function<bool()> cancelled) override
  {
    checkCancellation(cancelled);
    {
      std::unique_lock lock(*_costmap->getMutex());
      // Short formation legs can have a free centre but an occupied corner.
      // Validate the requested pose before starting a motion, even when the
      // lattice permits crossing unknown space or snapping to a nearby cell.
      const auto requested = maneuverPose(goal.pose);
      if (start.header.frame_id == _global_frame && goal.header.frame_id == _global_frame &&
          std::hypot(requested.x - start.pose.position.x,
                     requested.y - start.pose.position.y) <= 2.0 &&
          std::isfinite(requested.yaw)) {
        const auto fp = maneuverFootprint();
        unsigned int mx, my;
        if (!_costmap->worldToMap(requested.x, requested.y, mx, my)) {
          throw nav2_core::GoalOutsideMapBounds("Requested goal outside map");
        }
        if (fp.perimeter.empty() || !clearFootprint(requested, fp, 0., true)) {
          maneuver_cache_ = ManeuverCache{};
          throw nav2_core::GoalOccupied("Requested goal footprint is blocked");
        }
      }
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
    // A tight, collision-free start may have no room for the first lattice
    // turn. Before waiting for a failed search, find a forward exit whose
    // entire turn fits in a wider pocket. Never clear the start cell.
    if (local_goal && distance <= max_exit_distance) {
      std::unique_lock lock(*_costmap->getMutex());
      auto exit = checkedManeuver(start, goal, cancelled, RouteUse::Escape);
      if (!exit.path.poses.empty()) {
        if (exit.has_via) {
          maneuver_cache_.path = exit.path;
          maneuver_cache_.last_validated = Clock::now();
        }
        return exit.path;
      }
    }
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
    // A lattice heading bin can force a multi-metre loop just before
    // arrival. Try a direct pivot / forward / pivot to the requested pose.
    // Keep the entire padded sweep and the normal goal and progress gates.
    if (local_goal && distance > 1.e-4 && distance <= .19 &&
      (ordinary.poses.empty() || ordinary_length > distance + .30))
    {
      std::unique_lock lock(*_costmap->getMutex());
      auto finish = checkedManeuver(start, goal, cancelled, RouteUse::DirectFinish);
      if (!finish.path.poses.empty()) {return finish.path;}
    }
    // After a retreat the normal planner starts again at the measured
    // pose. Avoid sending a corner-cutting lattice route to the controller
    // when a continuous, fully checked pivot route is available instead.
    bool needs_detour = false;
    if (local_goal && distance <= max_exit_distance && !ordinary.poses.empty()) {
      std::unique_lock lock(*_costmap->getMutex());
      const auto fp = maneuverFootprint();
      auto prev = maneuverPose(start.pose);
      const auto clear = [&](const ManeuverPose & q) {
          checkCancellation(cancelled);
          return clearManeuverPose(q, fp) &&
                 clearFootprint(q, fp, .035);
        };
      if (!fp.perimeter.empty() && clear(prev)) {
        for (const auto & point : ordinary.poses) {
          const auto next = maneuverPose(point.pose);
          if (!clear(next) || !sampleManeuver(prev, next, fp, clear)) {
            needs_detour = true;
            break;
          }
          prev = next;
        }
      }
    }
    // Keep ordinary tracking when the route is already reasonably direct.
    if (local_goal && (needs_detour || ordinary.poses.empty() ||
      (distance <= max_exit_distance && ordinary_length > distance + std::max(0.30, 0.50 * distance))))
    {
      std::unique_lock lock(*_costmap->getMutex());
      auto [maneuver, has_via] = checkedManeuver(
        start, goal, cancelled,
        needs_detour ? RouteUse::Buffered :
        (ordinary.poses.empty() ? RouteUse::LastResort : RouteUse::Shortcut));
      if (!maneuver.poses.empty() &&
        (needs_detour || ordinary.poses.empty() || pathLength(maneuver) + 0.25 < ordinary_length))
      {
        if (has_via) {
          maneuver_cache_.path = maneuver;
          maneuver_cache_.last_validated = Clock::now();
        }
        return maneuver;
      }
    }
    checkCancellation(cancelled);
    // Preserve longer-range planning in partially explored areas. Classify
    // an unsuccessful search when the requested footprint itself is blocked.
    if (ordinary.poses.empty() && local_goal && distance > 2.0) {
      std::unique_lock lock(*_costmap->getMutex());
      const auto to = maneuverPose(goal.pose);
      const auto fp = maneuverFootprint();
      if (std::isfinite(to.yaw) && !fp.perimeter.empty() &&
          !clearFootprint(to, fp, 0., true)) {
        throw nav2_core::GoalOccupied("No route and the requested goal footprint is blocked");
      }
    }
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

  bool clearFootprint(const ManeuverPose & pose, const ManeuverFootprint & fp, double extra,
    bool report_goal = false) const
  {
    using namespace nav2_costmap_2d;
    unsigned int mx, my, x_min, y_min, x_max, y_max;
    const double c = std::cos(pose.yaw), s = std::sin(pose.yaw);
    const retreat::Box box(fp.perimeter);
    if (!box.valid()) {return false;}
    const double half_x = box.hx() + extra, half_y = box.hy() + extra;
    const double cx = pose.x + c * box.dx() - s * box.dy();
    const double cy = pose.y + s * box.dx() + c * box.dy();
    const double abs_c = std::abs(c), abs_s = std::abs(s);
    const double extent_x = half_x * abs_c + half_y * abs_s;
    const double extent_y = half_x * abs_s + half_y * abs_c;
    const auto reject = [&](const char * why, int cost, double x, double y) {
      if (report_goal) {
        RCLCPP_WARN(_logger, "Goal footprint blocked: goal=(%.3f,%.3f,%.3f) reason=%s "
          "world=(%.3f,%.3f) cost=%d", pose.x, pose.y, pose.yaw, why, x, y, cost);
      }
      return false;
    };
    if (!_costmap->worldToMap(pose.x, pose.y, mx, my) ||
      !_costmap->worldToMap(cx - extent_x, cy - extent_y, x_min, y_min) ||
      !_costmap->worldToMap(cx + extent_x, cy + extent_y, x_max, y_max))
    {
      return reject("map_boundary", -1, pose.x, pose.y);
    }
    const int center = _costmap->getCost(mx, my);
    if (center >= INSCRIBED_INFLATED_OBSTACLE) {
      return reject(center == NO_INFORMATION ? "unknown_center" :
        (center == LETHAL_OBSTACLE ? "occupied_center" : "inflated_center"),
        center, pose.x, pose.y);
    }
    const double cell_projection = 0.5 * _costmap->getResolution() * (abs_c + abs_s);
    for (auto row = y_min; row <= y_max; ++row) {
      for (auto column = x_min; column <= x_max; ++column) {
        if (_costmap->getCost(column, row) < LETHAL_OBSTACLE) {
          continue;
        }
        double x, y;
        _costmap->mapToWorld(column, row, x, y);
        const double dx = x - cx, dy = y - cy;
        // The grid-aligned bounding box supplies two separating axes. Test the
        // other two in body coordinates, accounting for the whole cell square.
        if (std::abs(c * dx + s * dy) <= half_x + cell_projection &&
          std::abs(-s * dx + c * dy) <= half_y + cell_projection)
        {
          const int cost = _costmap->getCost(column, row);
          return reject(cost == NO_INFORMATION ? "unknown_cell" : "occupied_cell", cost, x, y);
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
      pose, footprint, sampling_allowance) &&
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

  enum class RouteUse {Escape, Shortcut, Buffered, LastResort, DirectFinish};

  struct ShortRoute
  {
    nav_msgs::msg::Path path{};
    bool has_via{false};
  };

  ShortRoute checkedManeuver(
    const geometry_msgs::msg::PoseStamped & start,
    const geometry_msgs::msg::PoseStamped & goal,
    const std::function<bool()> & cancelled, RouteUse use) const
  {
    const auto from = maneuverPose(start.pose);
    const auto to = maneuverPose(goal.pose);
    const double distance = std::hypot(to.x - from.x, to.y - from.y);
    const double resolution = _costmap->getResolution();
    if (!std::isfinite(distance) || !std::isfinite(from.yaw) || !std::isfinite(to.yaw) ||
      resolution <= 0.0 || (distance < resolution && use != RouteUse::DirectFinish) ||
      distance > 5.0)
    {
      return {};
    }

    const auto footprint = maneuverFootprint();
    if (footprint.perimeter.empty()) {
      return {};
    }

    const bool escape_only = use == RouteUse::Escape;
    const auto room = [&](const ManeuverPose & pose, double extra) {
        return clearFootprint(pose, footprint, sampling_allowance + extra);
      };
    if (escape_only && room(from, exit_margin)) {
      return {};
    }
    const auto deadline = Clock::now() + std::chrono::milliseconds(60);
    const auto clear = [&](const ManeuverPose & pose) {
        checkCancellation(cancelled);
        // Never trade a feasible lattice path for a shortcut that grazes a
        // corner. Only last-resort routes may use the full narrow passage.
        return Clock::now() < deadline && clearManeuverPose(pose, footprint) &&
               (use != RouteUse::Buffered || room(pose, .03)) &&
               (use != RouteUse::Shortcut || room(pose, exit_margin));
      };
    if (!clear(from) || !clear(to)) {
      return {};
    }
    const auto sample = [&](const ManeuverPose & a, const ManeuverPose & b, const auto & visit) {
        return sampleManeuver(a, b, footprint, visit);
      };

    // Preserve the initial clearance band until the turn, including the
    // initial pivot. A tight doorway may still use ordinary planning.
    double floor = 0.0;
    if (escape_only) {
      for (double extra : {0.075, 0.05, 0.025}) {
        if (room(from, extra)) {
          floor = extra;
          break;
        }
      }
    }
    const auto prefix = [&](const ManeuverPose & pose) {
        return clear(pose) && (floor == 0.0 || room(pose, floor));
      };
    const auto pocket = [&](const ManeuverPose & pose) {
        return clear(pose) && (!escape_only || room(pose, exit_margin)) &&
               (use != RouteUse::Buffered || room(pose, .12));
      };
    const auto after_exit = [&](const ManeuverPose & pose) {
        return clear(pose) && (!escape_only || room(pose, preferred_margin_m)) &&
               (use != RouteUse::Buffered || room(pose, .10));
      };
    const double bearing = std::atan2(to.y - from.y, to.x - from.x);
    const ManeuverPose start_aligned{from.x, from.y, bearing};
    const ManeuverPose goal_aligned{to.x, to.y, bearing};
    std::vector<ManeuverPose> route;
    const double probe = std::min(0.30, distance);
    const ManeuverPose ahead{from.x + probe * std::cos(bearing),
      from.y + probe * std::sin(bearing), bearing};
    if ((!escape_only || room(ahead, exit_margin)) &&
      sample(from, start_aligned, prefix) && sample(start_aligned, ahead, prefix) &&
      sample(ahead, goal_aligned, after_exit) && sample(goal_aligned, to, after_exit))
    {
      route = {from, start_aligned, goal_aligned, to};
    } else if (use != RouteUse::DirectFinish && distance <= max_exit_distance) {
      const double max_length = std::min(max_exit_length, distance + 0.50);
      constexpr double preferred_exit_length = 0.25;
      constexpr double max_clearance_bonus = 0.14;
      double best_score = std::numeric_limits<double>::infinity();
      const double via_step = std::max(0.025, escape_only ? resolution : resolution / 2.0);
      // Test forward first, then both sides coarsely before filling in
      // intermediate angles. The deadline bounds the time under the map lock.
      constexpr int rays[] = {0, 3, -3, 6, -6, 9, -9, 12, -12, 15, -15, 18, -18,
        1, -1, 2, -2, 4, -4, 5, -5, 7, -7, 8, -8, 10, -10, 11, -11, 13, -13,
        14, -14, 16, -16, 17, -17};
      for (const int offset : rays) {
        if (Clock::now() >= deadline) {
          break;
        }
        const double heading = from.yaw + offset * (std::numbers::pi / 36.0);
        const ManeuverPose aligned{from.x, from.y, heading};
        if (!sample(from, aligned, prefix)) {
          continue;
        }
        ManeuverPose previous = aligned;
        for (double leg = via_step; leg <= 1.20 && leg < max_length; leg += via_step) {
          const ManeuverPose via{from.x + leg * std::cos(heading),
            from.y + leg * std::sin(heading), heading};
          // Along this ray, every farther waypoint uses the same safe prefix.
          if (!sample(previous, via, prefix)) {
            break;
          }
          previous = via;
          // A marginal corner after the pivot leaves no tracking tolerance.
          // Require a wider turning pocket on the optional buffered route.
          if (use == RouteUse::Buffered && !room(via, .12)) {continue;}
          if (escape_only && (leg < 0.15 || !room(via, exit_margin))) {
            continue;
          }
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
          if (sample(via, via_aligned, pocket) && sample(via_aligned, arrival, after_exit) &&
            sample(arrival, to, after_exit))
          {
            // Score both headings at the exit. Between them the original
            // padded swept-footprint test above still applies.
            const auto turn_clearance = [&](double margin) {
                return room(via, margin) && room(via_aligned, margin);
              };
            const double clearance_bonus =
              turn_clearance(0.05) ? max_clearance_bonus : turn_clearance(0.025) ? 0.07 : 0.0;
            // Prefer escaping straight ahead over turning beside the obstacle.
            const double pivot_cost = escape_only ?
              0.12 * std::abs(yawDifference(from.yaw, heading)) : 0.0;
            const double score = length + short_exit_cost - clearance_bonus + pivot_cost;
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

// Only the recovery branch uses this planner. Validate the complete forward
// continuation but send just the ordered reverse prefix to the recovery controller.
class ReverseExit : public CostAwareSmacLattice
{
protected:
  virtual bool allowIntermediateStop() const {return false;}

public:
  nav_msgs::msg::Path createPlan(
    const geometry_msgs::msg::PoseStamped & start,
    const geometry_msgs::msg::PoseStamped & goal,
    std::function<bool()> cancelled) override
  {
    using nav2_core::NoValidPathCouldBeFound;
    const auto from = maneuverPose(start.pose), to = maneuverPose(goal.pose);
    const auto footprint = maneuverFootprint();
    if (footprint.perimeter.empty() || start.header.frame_id != _global_frame ||
      goal.header.frame_id != _global_frame || !std::isfinite(from.yaw) ||
      !std::isfinite(to.yaw) || !std::isfinite(std::hypot(to.x - from.x, to.y - from.y)))
    {
      throw NoValidPathCouldBeFound("Invalid reverse plan frame or pose");
    }
    const auto clear = [&](const ManeuverPose & q) {
        checkCancellation(cancelled);
        return std::isfinite(q.yaw) && std::isfinite(q.x) && std::isfinite(q.y) &&
               clearManeuverPose(q, footprint);
      };
    struct Candidate {double score; nav_msgs::msg::Path path;};
    std::vector<Candidate> candidates;
    const auto valid = [&](const nav_msgs::msg::Path & path, ManeuverPose prev) {
        for (const auto & p : path.poses) {
          const auto q = maneuverPose(p.pose);
          if (!clear(q) || !sampleManeuver(prev, q, footprint, clear)) {return false;}
          prev = q;
        }
        return !path.poses.empty();
      };
    // Build a differential-drive reference from continuous distance and
    // curvature. Validate the end and the following forward path separately.
    const auto poseAt = [&](double curvature, double distance) {
        const double half = curvature * distance * .5;
        const double chord = -distance * (std::abs(half) < 1.e-8 ? 1. : std::sin(half) / half);
        return ManeuverPose{from.x + chord * std::cos(from.yaw + half),
          from.y + chord * std::sin(from.yaw + half), from.yaw + 2. * half};
      };
    const auto validExit = [&](const nav_msgs::msg::Path & path) {
        retreat::Window window(*_costmap, from, footprint.perimeter);
        double support = 0.;
        const auto visit = [&](const ManeuverPose & q) {
            checkCancellation(cancelled);
            return window.advance(q, support) &&
                   (window.engaged() || clear(q));
          };
        auto prev = from;
        if (!visit(prev)) {return false;}
        for (const auto & p : path.poses) {
          const auto q = maneuverPose(p.pose);
          if (!sampleManeuver(prev, q, footprint, visit) || !visit(q)) {return false;}
          prev = q;
        }
        if (!clear(prev) || support > -.035) {return false;}
        const ManeuverPose reserve{prev.x - retreat::reserve * std::cos(prev.yaw),
          prev.y - retreat::reserve * std::sin(prev.yaw), prev.yaw};
        return sampleManeuver(prev, reserve, footprint, visit) && visit(reserve);
      };
    const bool single = allowIntermediateStop();
    bool goal_clear;
    // A distant obstruction alone does not justify moving away from a goal.
    // Require a mapped lethal cell near the front or its swinging corners.
    // Unknown cells never constitute evidence for this decision.
    const auto constrained = [&]() {
        const double c = std::cos(from.yaw), s = std::sin(from.yaw);
        const retreat::Box box(footprint.perimeter);
        const double step = _costmap->getResolution() * .5;
        if (!box.valid() || !(step >= .0025 && step <= .03)) {return false;}
        for (double x = .0; x <= box.front + .55; x += step) {
          for (double y = -box.right - .14; y <= box.left + .14; y += step) {
            unsigned int i, j;
            if (_costmap->worldToMap(from.x + c*x - s*y, from.y + s*x + c*y, i, j) &&
              _costmap->getCost(i, j) == nav2_costmap_2d::LETHAL_OBSTACLE)
            {
              return true;
            }
          }
        }
        return false;
      };
    {
      std::unique_lock lock(*_costmap->getMutex());
      unsigned int gx, gy;
      if (single && !_costmap->worldToMap(to.x, to.y, gx, gy)) {
        throw nav2_core::GoalOutsideMapBounds("Retreat goal outside map");
      }
      goal_clear = clear(to);
      if (!goal_clear && (!single || !constrained())) {
        throw NoValidPathCouldBeFound("Retreat original goal blocked");
      }
      const retreat::Window initial(*_costmap, from, footprint.perimeter);
      if (!initial.clear(from) || (!initial.engaged() && !clear(from))) {
        throw NoValidPathCouldBeFound("Retreat start footprint occupied or unknown");
      }
      const double bearing = yawDifference(from.yaw, std::atan2(to.y - from.y, to.x - from.x));
      const double desired = std::clamp(.105 + .255 * std::abs(bearing) +
        .022 * std::hypot(to.x - from.x, to.y - from.y), retreat::minLength, retreat::maxLength);
      // Find the first collision along every sampled curve, including the
      // extra stopping observation. Do not jump over a blocked interval.
      const auto available = [&](double k) {
          double support = 0.;
          const double end = std::min(retreat::maxLength,
            retreat::maxTurn / std::max(std::abs(k), 1.e-6)) + retreat::reserve;
          double last = 0.;
          for (int i = 0; ; ++i) {
            const double d = std::min(i * .005, end);
            const auto q = poseAt(k, d);
            if (!initial.advance(q, support)) {break;}
            last = d;
            if (d >= end) {break;}
          }
          return last - retreat::reserve;
        };
      const double rear = available(0.);
      // Prefer a low-swing separation when the rear is tight. Leave a
      // range of curved alternatives for an obstructed straight exit.
      const double tight = std::clamp((desired - rear) / desired, 0., 1.);
      // A curve might squeeze past a rear corner, yet sacrifice the
      // turning pocket at the join. Prefer the length that fits without
      // swinging when it is enough. Keep all curves for the suffix check.
      const double preferred = rear >= retreat::minLength && rear < desired ?
        std::max(retreat::minLength, rear - .005) : desired;
      const double nominal = std::clamp(bearing / preferred,
        -retreat::maxCurvature, retreat::maxCurvature);
      const auto offer = [&](double k, double distance) {
          if (distance < retreat::minLength - 1.e-8) {return;}
          nav_msgs::msg::Path path;
          path.header = start.header;
          path.header.stamp = _clock->now();
          const auto steps = static_cast<int>(std::ceil(distance / retreat::stepLength));
          double cost = 0.;
          for (int i = 0; i <= steps; ++i) {
            const auto q = poseAt(k, distance * i / steps);
            auto point = start;
            point.header = path.header;
            point.pose.position.x = q.x;
            point.pose.position.y = q.y;
            auto & rotation = point.pose.orientation;
            rotation.x = rotation.y = 0.;
            rotation.z = std::sin(q.yaw * .5);
            rotation.w = std::cos(q.yaw * .5);
            path.poses.push_back(point);
            for (int sx : {-1,1}) {
              for (int sy : {-1,1}) {
                const double dx = sx * (footprint.half_x + .06);
                const double dy = sy * (footprint.half_y + .06);
                unsigned int mx, my;
                cost += _costmap->worldToMap(q.x + dx * std::cos(q.yaw) - dy * std::sin(q.yaw),
                  q.y + dx * std::sin(q.yaw) + dy * std::cos(q.yaw), mx, my) ?
                  _costmap->getCost(mx, my) / 255. : 1.;
              }
            }
          }
          const auto join = poseAt(k, distance);
          const double heading = std::atan2(to.y - join.y, to.x - join.x);
          const double score = .35 * cost / path.poses.size() +
            std::abs(yawDifference(join.yaw, heading)) + (2.5 + 4. * tight) * std::abs(distance - preferred) +
            (.30 + 6. * tight) * std::abs(k * distance);
          candidates.push_back({score, std::move(path)});
        };
      // Sample curvature around the goal bearing, including the continuous
      // heading match itself. Also explore shorter and longer joins so a
      // failed continuation at one distance need not reject a free corridor.
      for (int i = 0; i < 34; ++i) {
        checkCancellation(cancelled);
        const double k = i == 0 ? 0. : i == 1 ? nominal :
          retreat::maxCurvature * (2. * std::fmod((i - 1) * .618033988749895, 1.) - 1.);
        const double limit = i == 0 ? rear : available(k);
        if (limit < retreat::minLength) {continue;}
        const double best = std::min(preferred, limit);
        offer(k, best);
        for (double delta = _costmap->getResolution() * .5;
          delta < retreat::maxLength; delta += _costmap->getResolution() * .5)
        {
          if (best - delta >= retreat::minLength) {offer(k, best - delta);}
          if (best + delta <= limit) {offer(k, best + delta);}
        }
      }
    }
    if (candidates.empty()) {
      throw NoValidPathCouldBeFound("Retreat sweep or join blocked");
    }
    std::stable_sort(candidates.begin(), candidates.end(),
      [](const auto & a, const auto & b) {return a.score < b.score;});
    // Prefer a joined route. Leave enough of the stop watchdog for a
    // fresh locked sweep and the controller's scan/standstill handshake.
    const auto deadline = Clock::now() + std::chrono::milliseconds(single ? 400 : 850);
    size_t swept_out = 0, suffix_failed = 0, join_failed = 0;
    bool timed_out = false;
    for (auto & candidate : candidates) {
      if (!goal_clear) {break;}
      checkCancellation(cancelled);
      if (Clock::now() >= deadline) {timed_out = true; break;}
      {
        std::unique_lock lock(*_costmap->getMutex());
        if (!validExit(candidate.path)) {++swept_out; continue;}
      }
      const auto & join = candidate.path.poses.back();
      nav_msgs::msg::Path suffix;
      try {
        maneuver_cache_ = ManeuverCache{};
        suffix = CostAwareSmacLattice::createPlan(join, goal, cancelled);
      } catch (const NoValidPathCouldBeFound &) {
        ++suffix_failed;
        continue;
      } catch (const nav2_core::PlannerTimedOut &) {
        if (!single) {throw;}
        timed_out = true;
        break;
      } catch (const nav2_core::GoalOccupied &) {
        if (!single) {throw;}
        goal_clear = false;
        break;
      } catch (const nav2_core::StartOccupied &) {
        if (!single) {throw;}
        ++join_failed;
        continue;
      }
      std::unique_lock lock(*_costmap->getMutex());
      if (!validExit(candidate.path)) {++swept_out; continue;}
      if (!valid(suffix, maneuverPose(join.pose))) {
        // The lattice can cut a corner between grid poses. Try a sampled
        // pivot / forward / pivot route under the same full footprint.
        if (Clock::now() >= deadline) {timed_out = true; break;}
        suffix = checkedManeuver(join, goal, cancelled, RouteUse::LastResort).path;
        if (!valid(suffix, maneuverPose(join.pose))) {++suffix_failed; continue;}
      }
      const auto prev = maneuverPose(suffix.poses.back().pose);
      if (std::hypot(prev.x - to.x, prev.y - to.y) <= 0.15 &&
        clear(to) && sampleManeuver(prev, to, footprint, clear))
      {
        checkCancellation(cancelled);
        if (single) {
          RCLCPP_INFO(_logger, "SingleExit joined route, reverse=%.3f", pathLength(candidate.path));
        }
        return candidate.path;
      }
      ++join_failed;
    }
    RCLCPP_INFO(_logger,
      "Retreat: candidates=%zu goal_clear=%d sweep_failed=%zu suffix_failed=%zu join_failed=%zu timeout=%d",
      candidates.size(), int(goal_clear), swept_out, suffix_failed, join_failed, int(timed_out));
    if (single) {
      const auto limit = Clock::now() + std::chrono::milliseconds(95);
      for (auto & candidate : candidates) {
        checkCancellation(cancelled);
        std::unique_lock lock(*_costmap->getMutex());
        if (Clock::now() >= limit) {
          throw NoValidPathCouldBeFound("Retreat stop sweep budget expired");
        }
        unsigned int gx, gy;
        if (!_costmap->worldToMap(to.x, to.y, gx, gy) || !constrained()) {
          throw NoValidPathCouldBeFound("Retreat stop not justified by local front obstacle");
        }
        // Never reuse an old clearance result after searching for a suffix.
        // validExit includes the start, swept turns, endpoint and 4 cm beyond.
        if (!validExit(candidate.path)) {continue;}
        checkCancellation(cancelled);
        candidate.path.header.stamp = _clock->now();
        for (auto & p : candidate.path.poses) {p.header = candidate.path.header;}
        RCLCPP_INFO(_logger, "SingleExit checked intermediate stop, reverse=%.3f",
          pathLength(candidate.path));
        return candidate.path;
      }
      throw NoValidPathCouldBeFound("Retreat stop sweep or braking reserve blocked");
    }
    throw NoValidPathCouldBeFound("No checked retreat with a forward continuation");
  }
};

// Only the single-goal recovery tree opts into this policy.
class SingleExit final : public ReverseExit
{
protected:
  bool allowIntermediateStop() const override {return true;}
};
}  // namespace aether_cost_aware_smac

PLUGINLIB_EXPORT_CLASS(aether_cost_aware_smac::CostAwareSmacLattice, nav2_core::GlobalPlanner)
PLUGINLIB_EXPORT_CLASS(aether_cost_aware_smac::ReverseExit, nav2_core::GlobalPlanner)
PLUGINLIB_EXPORT_CLASS(aether_cost_aware_smac::SingleExit, nav2_core::GlobalPlanner)
