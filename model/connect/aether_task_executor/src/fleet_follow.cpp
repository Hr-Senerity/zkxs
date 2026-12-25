#include "aether_task_executor/node.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>
#include <regex>

#include "ament_index_cpp/get_package_share_directory.hpp"

namespace aether_task_executor
{
void TaskExecutor::configure_fleet_follow()
{
  if (!declare_parameter("enable_fleet_follow", false)) {
    return;
  }
  fleet_tree_ = ament_index_cpp::get_package_share_directory("aether_task_executor") +
    "/config/fleet_follow.xml";
  follow_goal_ = create_publisher<geometry_msgs::msg::PoseStamped>("/goal_update", 1);
  fleet_server_ = create_service<Fleet>("~/fleet_follow",
    [this](Fleet::Request::SharedPtr req, Fleet::Response::SharedPtr out) {
      fleet_request(*req, *out);
    });
  fleet_watchdog_ = create_wall_timer(Millis(20), [this] {
    if (attempt_ && !attempt_->stop_result) {
      if (const auto error = follow_guard_error()) {
        start_stop(Task::BLOCKED, error);
      }
    }
  });
}

std::optional<TaskExecutor::Clock::time_point> TaskExecutor::reference_deadline(
  const Fleet::Request & req)
{
  const auto unix_ms = std::chrono::duration_cast<Millis>(
    std::chrono::system_clock::now().time_since_epoch()).count();
  if (unix_ms <= 0 || req.ttl_ms == 0 || req.ttl_ms > 600 ||
    req.expires_at_unix_ms <= static_cast<uint64_t>(unix_ms))
  {
    return std::nullopt;
  }
  const auto remaining = req.expires_at_unix_ms - static_cast<uint64_t>(unix_ms);
  // Allow 25 ms of positive wall clock skew, without extending the declared TTL.
  if (remaining > req.ttl_ms + 25u) {
    return std::nullopt;
  }
  return Clock::now() + Millis(std::min<uint64_t>(req.ttl_ms, remaining));
}

const char * TaskExecutor::follow_guard_error() const
{
  if (!task().continuous_follow) {
    return nullptr;
  }
  if (!fleet_reference_ || Clock::now() >= fleet_reference_->deadline) {
    return "REFERENCE_EXPIRED";
  }
  const auto & ref = fleet_reference_->last;
  if (!fresh(lease_, lease_timeout_) || !lease_->message.active ||
    lease_->message.lease_epoch != ref.lease_epoch ||
    lease_->message.lease_id != ref.lease_id || lease_->message.principal != ref.principal)
  {
    return "LEASE_EXPIRED";
  }
  return nullptr;
}

void TaskExecutor::publish_follow_goal()
{
  geometry_msgs::msg::PoseStamped goal;
  goal.header.frame_id = "map";
  goal.header.stamp = now();
  goal.pose.position.x = task().x_m;
  goal.pose.position.y = task().y_m;
  goal.pose.orientation.z = std::sin(task().yaw_rad / 2);
  goal.pose.orientation.w = std::cos(task().yaw_rad / 2);
  follow_goal_->publish(goal);
}

void TaskExecutor::fleet_request(const Fleet::Request & req, Fleet::Response & out)
{
  using Request = Fleet::Request;
  static const std::regex uuid("[a-fA-F0-9]{8}(-[a-fA-F0-9]{4}){3}-[a-fA-F0-9]{12}");
  if (req.vehicle_id != vehicle_id_ || req.request_id.size() != 36 ||
    !std::regex_match(req.request_id, uuid) || req.principal.empty() || req.principal.size() > 64 ||
    req.lease_id.empty() || req.lease_id.size() > 64 || req.fleet_session_id.empty() ||
    req.fleet_session_id.size() > 128 || req.leader_epoch == 0 || req.reference_version == 0 ||
    req.registration_revision == 0 || req.reference_seq == 0 ||
    !std::isfinite(req.goal.x_m) || !std::isfinite(req.goal.y_m) ||
    !std::isfinite(req.goal.yaw_rad) || req.goal.yaw_rad < -std::numbers::pi ||
    req.goal.yaw_rad >= std::numbers::pi || req.ttl_ms == 0 || req.ttl_ms > 600)
  {
    out.error_code = "INVALID_ARGUMENT";
    return;
  }
  if (req.operation == Request::START || req.operation == Request::RESUME) {
    Mutate::Request mutation;
    mutation.operation = req.operation == Request::START ?
      Mutate::Request::NAVIGATE_TO_POSE : Mutate::Request::RESUME;
    mutation.vehicle_id = req.vehicle_id;
    mutation.principal = req.principal;
    mutation.lease_id = req.lease_id;
    mutation.lease_epoch = req.lease_epoch;
    mutation.task_id = req.task_id;
    mutation.request_id = req.request_id;
    mutation.expected_revision = req.expected_revision;
    mutation.binding = req.binding;
    mutation.x_m = req.goal.x_m;
    mutation.y_m = req.goal.y_m;
    mutation.yaw_rad = req.goal.yaw_rad;
    mutation.lookup_only = req.lookup_only;
    Mutate::Response reply;
    mutate(mutation, reply, &req);
    out.accepted = reply.accepted;
    out.error_code = reply.error_code;
    out.task = reply.task;
    return;
  }
  if (req.operation != Request::UPDATE) {
    out.error_code = "INVALID_ARGUMENT";
    return;
  }
  if (!attempt_ || !fleet_reference_ || journal_.latest_id != req.task_id ||
    !task().continuous_follow)
  {
    out.error_code = "NOT_FOUND";
    return;
  }
  auto & ref = *fleet_reference_;
  if (ref.last.lease_id != req.lease_id || ref.last.lease_epoch != req.lease_epoch ||
    ref.last.principal != req.principal)
  {
    out.error_code = "LEASE_EXPIRED";
    return;
  }
  if (req.fleet_session_id != ref.last.fleet_session_id || req.leader_epoch != ref.last.leader_epoch ||
    req.reference_version != ref.last.reference_version ||
    req.registration_revision != ref.last.registration_revision || task().binding != req.binding)
  {
    out.error_code = "STALE_CONTEXT";
    return;
  }
  if (req.request_id == ref.last.request_id) {
    auto prior = ref.last;
    prior.lookup_only = req.lookup_only;
    if (prior == req) {
      out.accepted = true;
      out.task = task();
    } else {
      out.error_code = "ID_CONFLICT";
    }
    return;
  }
  if (req.lookup_only) {
    out.error_code = "NOT_FOUND";
    return;
  }
  if (const auto why = follow_guard_error()) {
    if (!attempt_->stop_result) {
      start_stop(Task::BLOCKED, why);
    }
    out.error_code = why;
    return;
  }
  if (attempt_->stop_result || storage_failed_ || recovery_required_ || estop() ||
    (task().status != Task::ACCEPTED && task().status != Task::RUNNING))
  {
    out.error_code = "NOT_READY";
    return;
  }
  if (lease_->message.revision != req.expected_revision) {
    out.error_code = "STALE_REVISION";
    return;
  }
  if (req.reference_seq <= task().reference_seq) {
    out.error_code = "STALE_REFERENCE";
    return;
  }
  if (const auto why = readiness_error(req.binding, false, false)) {
    out.error_code = why;
    return;
  }
  const auto deadline = reference_deadline(req);
  if (!deadline) {
    out.error_code = "REFERENCE_EXPIRED";
    return;
  }
  ref = {req, *deadline};
  task().reference_seq = req.reference_seq;
  task().x_m = req.goal.x_m;
  task().y_m = req.goal.y_m;
  task().yaw_rad = req.goal.yaw_rad;
  task().updated_at = now();
  // Updates feed the existing Nav2 tree. The task ID, goal and control revision stay stable.
  if (attempt_->sent) {
    publish_follow_goal();
  }
  publish();
  out.accepted = true;
  out.task = task();
}
}
