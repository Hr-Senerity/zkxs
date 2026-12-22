#include "zkxs_task_executor/node.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>

namespace zkxs_task_executor
{
namespace
{
constexpr double entry_radius = 0.12;
constexpr double join_radius = 0.17;
constexpr double max_entry = 2.0;
constexpr double bypass_span = 1.60;

geometry_msgs::msg::PoseStamped checkpoint(
  const msg::TaskStatus & task, std::size_t segment, double fraction)
{
  const auto & a = task.path[segment];
  const auto & b = task.path[segment + 1];
  const double yaw = a.yaw_rad +
    fraction * std::remainder(b.yaw_rad - a.yaw_rad, 2 * std::numbers::pi);
  geometry_msgs::msg::PoseStamped q;
  q.header.frame_id = "map";
  q.pose.position.x = std::lerp(a.x_m, b.x_m, fraction);
  q.pose.position.y = std::lerp(a.y_m, b.y_m, fraction);
  q.pose.orientation.z = std::sin(yaw / 2);
  q.pose.orientation.w = std::cos(yaw / 2);
  return q;
}

bool valid_connector(const nav_msgs::msg::Path & path, const geometry_msgs::msg::Point & target,
  double x, double y)
{
  if (path.header.frame_id != "map" || path.poses.size() < 2 || path.poses.size() > 512) {
    return false;
  }
  const double dx = target.x - x, dy = target.y - y;
  const double chord = std::hypot(dx, dy);
  if (chord < 0.05 || chord > max_entry) {return false;}
  double last_x = x, last_y = y, length = 0.;
  for (const auto & q : path.poses) {
    const auto & p = q.pose.position;
    const auto & r = q.pose.orientation;
    const double norm = r.x*r.x + r.y*r.y + r.z*r.z + r.w*r.w;
    if (!std::isfinite(p.z) || !std::isfinite(norm) || std::abs(norm - 1.) > 0.01) {return false;}
    const double step = std::hypot(p.x - last_x, p.y - last_y);
    const double along = ((p.x - x) * dx + (p.y - y) * dy) / chord;
    const double side = std::abs((p.x - x) * dy - (p.y - y) * dx) / chord;
    if ((!q.header.frame_id.empty() && q.header.frame_id != "map") ||
      !std::isfinite(step) || step > 0.18 || side > 0.90 || along < -0.10 || along > chord + 0.15)
    {
      return false;
    }
    length += step;
    last_x = p.x;
    last_y = p.y;
  }
  return length <= chord + 1.6 && std::hypot(last_x - target.x, last_y - target.y) <= 0.05 &&
    std::hypot(path.poses.front().pose.position.x - x, path.poses.front().pose.position.y - y) <= 0.12;
}
}  // namespace

bool TaskExecutor::route_authorized() const
{
  const auto & owner = attempt_->route.owner;
  return fresh(lease_, lease_timeout_) && lease_->message.active &&
    owner.lease_id == lease_->message.lease_id && owner.lease_epoch == lease_->message.lease_epoch &&
    owner.principal == lease_->message.principal;
}

bool TaskExecutor::route_position(double & x, double & y) const
{
  try {
    const auto pose = path_tf_->lookupTransform("map", "base_link", tf2::TimePointZero);
    const auto age = now().nanoseconds() - stamp_ns(pose.header.stamp);
    x = pose.transform.translation.x;
    y = pose.transform.translation.y;
    return age >= 0 && age <= 500000000 && std::isfinite(x) && std::isfinite(y);
  } catch (const tf2::TransformException &) {
    return false;
  }
}

// Only skip a bounded, nearly straight stretch. Never jump across a bend,
// loop or endpoint just because another part of the drawing is nearby.
bool TaskExecutor::select_rejoin(RouteState & route)
{
  const auto & line = task();
  const auto start = checkpoint(line, line.path_segment, line.path_fraction).pose.position;
  double x, y;
  if (!route_position(x, y) || std::hypot(x - start.x, y - start.y) > 0.20) {return false;}
  double arc = 0.;
  for (std::size_t i = line.path_segment; i + 1 < line.path.size(); ++i) {
    const auto & a = line.path[i];
    const auto & b = line.path[i + 1];
    const double len = std::hypot(b.x_m - a.x_m, b.y_m - a.y_m);
    const double from = i == line.path_segment ? line.path_fraction : 0.;
    if (arc + (1. - from) * len >= bypass_span) {
      const double fraction = from + (bypass_span - arc) / len;
      auto dest = checkpoint(line, i, fraction);
      const auto & q = dest.pose.position;
      const double dx = q.x - start.x, dy = q.y - start.y;
      if (std::hypot(dx, dy) < 0.96 * bypass_span) {return false;}
      double left = len * (1. - fraction);
      for (std::size_t j = i + 1; j + 1 < line.path.size(); ++j) {
        left += std::hypot(line.path[j+1].x_m - line.path[j].x_m,
          line.path[j+1].y_m - line.path[j].y_m);
      }
      if (left < 0.35) {return false;}
      for (std::size_t j = line.path_segment; j <= i; ++j) {
        const auto & p = line.path[j];
        const auto & next = line.path[j+1];
        const double ux = next.x_m - p.x_m, uy = next.y_m - p.y_m;
        if (ux * dx + uy * dy < 0.80 * bypass_span * std::hypot(ux, uy)) {return false;}
      }
      route.target = dest;
      route.segment = static_cast<uint16_t>(i);
      route.fraction = fraction;
      return true;
    }
    arc += (1. - from) * len;
  }
  return false;
}

void TaskExecutor::plan_connector(RouteState & route)
{
  if (route.requested == Clock::time_point{}) {route.requested = Clock::now();}
  if (!route_planner_->action_server_is_ready()) {
    if (Clock::now() - route.requested >= action_timeout_) {
      start_stop(Task::BLOCKED, "ROUTE_PLANNER_UNAVAILABLE");
    }
    return;
  }
  Plan::Goal goal;
  goal.goal = route.target;
  goal.goal.header.stamp = now();
  goal.planner_id = "GridBased";
  goal.use_start = false;
  route.planning = true;
  route.requested = Clock::now();
  const auto id = task().task_id;
  const auto epoch = task().execution_epoch;
  const auto serial = ++attempt_->action_serial;
  // Planning grants no drive authority. A stale reply can never dispatch a goal.
  const auto valid = [this, id, epoch, serial] {
      return matches(id, epoch) && !attempt_->stop_result && attempt_->route.planning &&
        attempt_->action_serial == serial;
    };
  rclcpp_action::Client<Plan>::SendGoalOptions options;
  options.goal_response_callback = [this, valid](auto handle) {
      if (valid() && !handle) {start_stop(Task::BLOCKED, "PATH_BLOCKED");}
    };
  options.result_callback = [this, valid](const auto & r) {
      if (!valid()) {return;}
      auto & leg = attempt_->route;
      leg.planning = false;
      if (r.code != rclcpp_action::ResultCode::SUCCEEDED || !r.result ||
        r.result->error_code || r.result->path.poses.empty() ||
        Clock::now() - leg.requested > action_timeout_)
      {
        start_stop(Task::BLOCKED, "PATH_BLOCKED");
        return;
      }
      leg.connector = r.result->path;
    };
  route_planner_->async_send_goal(goal, options);
}

bool TaskExecutor::prepare_route(Attempt & execution)
{
  auto & route = execution.route;
  if (route.leg == RouteLeg::Original) {return true;}
  if (route.planning) {
    if (Clock::now() - route.requested > action_timeout_) {
      start_stop(Task::BLOCKED, "ROUTE_PLAN_TIMEOUT");
    }
    return false;
  }
  double x, y;
  if (!route_position(x, y)) {
    start_stop(Task::BLOCKED, "TF_STALE");
    return false;
  }
  if (route.leg == RouteLeg::CheckStart) {
    route.target = checkpoint(task(), task().path_segment, task().path_fraction);
    const auto & p = route.target.pose.position;
    const double d = std::hypot(x - p.x, y - p.y);
    if (d <= entry_radius) {
      route.leg = RouteLeg::Original;
      return true;
    }
    if (d > max_entry) {
      start_stop(Task::BLOCKED, "ROUTE_START_TOO_FAR");
      return false;
    }
    route.leg = RouteLeg::Entry;
  }
  if (route.connector.poses.empty()) {
    plan_connector(route);
    return false;
  }
  if (!valid_connector(route.connector, route.target.pose.position, x, y)) {
    start_stop(Task::BLOCKED, "PATH_BLOCKED");
    return false;
  }
  route.connector.poses.back().pose.orientation = route.target.pose.orientation;
  return true;
}

// Called only after goal settlement, authorization revocation and fresh
// standstill confirmation. Preserve the enclosing task deadline across legs.
void TaskExecutor::switch_route_leg(Attempt & execution)
{
  auto & route = execution.route;
  if (estop()) {
    start_stop(Task::WAIT_ESTOP, "ESTOP_ACTIVE");
    return;
  }
  if (!route_authorized() || storage_failed_ || Clock::now() - execution.stopped_at >= stop_timeout_) {
    start_stop(Task::FAILED, storage_failed_ ? "STORAGE_FAILED" :
      !route_authorized() ? "LEASE_EXPIRED" : "STOP_UNCONFIRMED");
    return;
  }
  if (const auto error = start_error(task().binding, false, true)) {
    start_stop(Task::BLOCKED, error);
    return;
  }
  if (route.leg == RouteLeg::Original) {
    route.leg = RouteLeg::Bypass;
  } else {
    const auto & p = route.target.pose.position;
    double x, y;
    if (!route_position(x, y) || std::hypot(x - p.x, y - p.y) > join_radius) {
      start_stop(Task::BLOCKED, "ROUTE_JOIN_MISSED");
      return;
    }
    if (route.leg == RouteLeg::Bypass) {
      task().path_segment = route.segment;
      task().path_fraction = route.fraction;
      ++task().recoveries;
    }
    route.leg = RouteLeg::Original;
  }
  route.connector = nav_msgs::msg::Path();
  route.requested = Clock::time_point{};
  route.anchored = false;
  route.credit = 0.04;
  const auto started = execution.started;
  const auto serial = execution.action_serial;
  RouteState next = std::move(route);
  execution = Attempt();
  execution.started = started;
  execution.action_serial = serial + 1;
  execution.route = std::move(next);
  task().has_feedback = false;
  task().controller_speed_mps = 0.;
  if (execution.route.leg == RouteLeg::Original) {
    task().nav2_error_code = 0;
    task().nav2_error_message.clear();
  }
  transition(Task::RUNNING, "ROUTE_HANDOFF");
}
}  // namespace zkxs_task_executor
