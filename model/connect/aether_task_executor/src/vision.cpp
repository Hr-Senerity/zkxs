#include "aether_task_executor/node.hpp"
#include "aether_task_executor/program_manager.hpp"

#include <algorithm>
#include <limits>
#include <random>

namespace aether_task_executor
{
namespace
{
using namespace std::chrono_literals;
constexpr auto endpoint_timeout = 500ms;
constexpr auto transition_timeout = 5s;
constexpr uint32_t max_vision_id = std::numeric_limits<int32_t>::max();
}

void TaskExecutor::configure_vision()
{
  std::random_device entropy;
  for (int i = 0; i < 4; ++i) {
    vision_command_.controller_id += std::to_string(entropy()) + "-";
  }
  vision_command_.vehicle_id = vehicle_id_;
  vision_view_.vehicle_id = vehicle_id_;
  vision_view_.result = "NONE";
  const auto qos = rclcpp::QoS(1).reliable();
  vision_command_publisher_ = create_publisher<msg::VisionCommand>("/vision/control/command", qos);
  vision_view_publisher_ = create_publisher<msg::VisionView>("~/vision_state", qos);
  vision_endpoint_sub_ = create_subscription<msg::VisionEndpoint>("/vision/control/status", qos,
    [this](msg::VisionEndpoint::ConstSharedPtr message) {
      if (message->vehicle_id == vehicle_id_ && !message->endpoint_id.empty() &&
        message->available_vision_ids.size() <= 256 && message->status <= msg::VisionEndpoint::FAILED)
      {
        if (vision_ && vision_endpoint_ && vision_endpoint_->message.endpoint_id == message->endpoint_id &&
          (message->controller_id != vision_command_.controller_id ||
          message->generation != vision_command_.generation))
        {
          return;
        }
        update(vision_endpoint_, *message, endpoint_timeout);
        if (vision_ && vision_->target && fresh(vision_endpoint_, endpoint_timeout) &&
          vision_endpoint_->message.endpoint_id != vision_->endpoint_id)
        {
          stop_vision("VISION_UNAVAILABLE");
        }
      }
    });
  vision_server_ = create_service<srv::SetVision>("~/set_vision",
    [this](const srv::SetVision::Request::SharedPtr request, srv::SetVision::Response::SharedPtr reply) {
      vision_request(*request, *reply);
    });
}

bool TaskExecutor::vision_matches_lease(const srv::SetVision::Request & request) const
{
  return fresh(lease_, lease_timeout_) && lease_->message.active &&
         lease_->message.lease_id == request.lease_id && lease_->message.lease_epoch == request.lease_epoch &&
         lease_->message.principal == request.principal;
}

const char * TaskExecutor::vision_safety_error() const
{
  if (estop()) {
    return "ESTOP_ACTIVE";
  }
  if (teleop_ || attempt_ || recovery_required_ || (maps_ && maps_->busy()) ||
    (programs_ && programs_->busy()) || program_stop_deadline_ != Clock::time_point{})
  {
    return "TASK_BUSY";
  }
  if (storage_failed_) {
    return "STORAGE_FAILED";
  }
  if (!fresh(drive_, drive_timeout_) || !drive_->message.healthy ||
    !automatic_drive(drive_->message) ||
    !fresh(arbiter_, drive_timeout_) || !arbiter_->message.health_fresh || !arbiter_->message.drive_healthy)
  {
    return "DRIVE_UNAVAILABLE";
  }
  return nullptr;
}

void TaskExecutor::command_vision(uint32_t id)
{
  ++vision_command_.generation;
  vision_command_.vision_id = id;
  vision_command_.authorization_epoch = 0;
}

void TaskExecutor::stop_vision(const char * reason)
{
  auto & session = *vision_;
  session.target = 0;
  session.grant = 0;
  session.revoke = allocate_epoch();
  session.zero_stamp = 0;
  session.phase = VisionPhase::STOPPING;
  session.deadline = Clock::now() + transition_timeout;
  if (session.revoke) {
    highest_epoch_ = session.revoke;
    authorize(session.revoke, Authorization::NONE);
  }
  command_vision(0);
  if (reason) {
    vision_view_.result = "FAILED";
    vision_view_.error_code = reason;
  }
}

void TaskExecutor::vision_request(const srv::SetVision::Request & request, srv::SetVision::Response & reply)
{
  const auto age = now().nanoseconds() - stamp_ns(request.stamp);
  if (request.vehicle_id != vehicle_id_ || request.vision_id == 0 || request.vision_id > max_vision_id ||
    request.request_id.size() != 36 || age < -25000000 || age >= 250000000)
  {
    reply.error_code = "INVALID_ARGUMENT";
    return;
  }
  if (last_vision_request_ && request.request_id == last_vision_request_->request_id &&
    request.principal == last_vision_request_->principal &&
    request.lease_epoch == last_vision_request_->lease_epoch &&
    request.lease_id == last_vision_request_->lease_id)
  {
    if (request.vision_id == last_vision_request_->vision_id && request.active == last_vision_request_->active) {
      reply = last_vision_response_;
    } else {
      reply.error_code = "ID_CONFLICT";
    }
    return;
  }
  if (request.lookup_only) {
    reply.error_code = "TIMEOUT";
    return;
  }
  if (!vision_matches_lease(request)) {
    reply.error_code = "LEASE_EXPIRED";
    return;
  }
  if (lease_->message.revision != request.expected_revision) {
    reply.error_code = "STALE_REVISION";
    return;
  }
  tick_vision();
  if (request.active) {
    if (!fresh(vision_endpoint_, endpoint_timeout)) {
      reply.error_code = "FEATURE_DISABLED";
      return;
    }
    const auto & available = vision_endpoint_->message.available_vision_ids;
    if (std::find(available.begin(), available.end(), request.vision_id) == available.end()) {
      reply.error_code = "INVALID_ARGUMENT";
      return;
    }
    if (const auto error = vision_safety_error()) {
      reply.error_code = error;
      return;
    }
  }

  reply.operation_id = request.request_id;
  reply.result = "SUCCEEDED";
  if (vision_ && ((request.active && vision_->target == request.vision_id &&
    vision_->phase != VisionPhase::RUNNING) || (!request.active && !vision_->target &&
    !vision_->owner.active && vision_->owner.vision_id == request.vision_id &&
    vision_view_.result == "PENDING")))
  {
    reply.operation_id = vision_view_.request_id;
    reply.result = "PENDING";
  } else if (request.active && vision_ && vision_->phase != VisionPhase::RUNNING) {
    reply.error_code = "VISION_BUSY";
    return;
  } else if (request.active && !vision_ &&
    (!stopped() || arbiter_->message.source != Authorization::NONE ||
    arbiter_->message.state != Arbiter::LOCKED || !arbiter_->message.standstill_confirmed))
  {
    reply.error_code = "NOT_READY";
    return;
  } else if ((request.active && (!vision_ || vision_->target != request.vision_id)) ||
    (!request.active && vision_ && vision_->target == request.vision_id))
  {
    if (!allocate_epoch()) {
      reply.error_code = "NOT_READY";
      return;
    }
    if (!vision_) {
      vision_.emplace();
    }
    vision_->owner = request;
    stop_vision(nullptr);
    vision_->target = request.active ? request.vision_id : 0;
    vision_->endpoint_id = vision_endpoint_ ? vision_endpoint_->message.endpoint_id : "";
    vision_view_.request_id = request.request_id;
    vision_view_.result = reply.result = "PENDING";
    vision_view_.error_code.clear();
    publish_vision();
  }
  last_vision_request_ = request;
  last_vision_response_ = reply;
}

void TaskExecutor::tick_vision()
{
  using Endpoint = msg::VisionEndpoint;
  const auto * endpoint = fresh(vision_endpoint_, endpoint_timeout) ? &vision_endpoint_->message : nullptr;
  if (!vision_ && !attempt_ && !teleop_ && !program_zero_epoch_ &&
    ((endpoint && endpoint->vision_id != 0) ||
    (fresh(arbiter_, drive_timeout_) && arbiter_->message.source == Authorization::VISION)))
  {
    // Recover an orphaned Vision run without restoring its old authority.
    vision_.emplace();
    vision_->current = endpoint ? endpoint->vision_id : 0;
    stop_vision(nullptr);
  }
  if (!vision_) {
    publish_vision();
    return;
  }
  auto & session = *vision_;
  if (session.target) {
    const bool advertised = endpoint && std::find(endpoint->available_vision_ids.begin(),
      endpoint->available_vision_ids.end(), session.target) != endpoint->available_vision_ids.end();
    const auto error = !vision_matches_lease(session.owner) ? "LEASE_EXPIRED" :
      lease_->message.revision != session.owner.expected_revision ? "STALE_REVISION" :
      !advertised || endpoint->endpoint_id != session.endpoint_id ? "VISION_UNAVAILABLE" : vision_safety_error();
    if (error) {
      stop_vision(error);
    }
  }
  if (session.phase != VisionPhase::RUNNING && Clock::now() >= session.deadline) {
    if (session.target) {
      stop_vision("VISION_TIMEOUT");
    } else if (vision_view_.result == "PENDING") {
      vision_view_.result = "FAILED";
      vision_view_.error_code = "VISION_TIMEOUT";
    }
  }
  const bool matches_command = endpoint && endpoint->controller_id == vision_command_.controller_id &&
    endpoint->generation == vision_command_.generation;

  if (session.phase == VisionPhase::STOPPING || session.phase == VisionPhase::WAITING_STANDSTILL) {
    if (!session.revoke || (fresh(arbiter_, drive_timeout_) &&
      arbiter_->message.lease_epoch > session.revoke))
    {
      session.revoke = allocate_epoch();
      highest_epoch_ = std::max(highest_epoch_, session.revoke);
      session.zero_stamp = 0;
    }
    if (session.revoke) {
      authorize(session.revoke, Authorization::NONE);
    }
    if (matches_command && endpoint->status == Endpoint::STOPPED && endpoint->vision_id == 0) {
      session.current = 0;
      session.phase = VisionPhase::WAITING_STANDSTILL;
      if (accepted_arbiter(session.revoke)) {
        if (!session.zero_stamp) {
          session.zero_stamp = stamp_ns(arbiter_->message.stamp);
        }
        if (stopped() && arbiter_->message.standstill_confirmed &&
          stamp_ns(drive_->message.stamp) > session.zero_stamp)
        {
          if (session.target) {
            command_vision(session.target);
            session.phase = VisionPhase::STARTING;
            session.deadline = Clock::now() + transition_timeout;
          } else {
            if (vision_view_.result == "PENDING") {
              vision_view_.result = "SUCCEEDED";
            }
            vision_.reset();
          }
        }
      }
    } else {
      session.phase = VisionPhase::STOPPING;
      session.zero_stamp = 0;
    }
  } else if (matches_command && endpoint->status == Endpoint::READY && endpoint->vision_id == session.target) {
    session.current = session.target;
    if (!session.grant && accepted_arbiter(session.revoke) && stopped() &&
      arbiter_->message.standstill_confirmed)
    {
      session.grant = allocate_epoch();
      highest_epoch_ = std::max(highest_epoch_, session.grant);
    }
    if (session.grant) {
      const auto & reported = arbiter_->message;
      if (reported.lease_epoch > session.grant ||
        (reported.lease_epoch == session.grant && reported.source != Authorization::VISION) ||
        (session.phase == VisionPhase::RUNNING && reported.lease_epoch != session.grant))
      {
        stop_vision("ARBITER_AUTHORIZATION_LOST");
      } else {
        authorize(session.grant, Authorization::VISION);
        if (reported.lease_epoch == session.grant && session.phase != VisionPhase::RUNNING) {
          session.phase = VisionPhase::RUNNING;
          vision_view_.result = "SUCCEEDED";
        }
      }
    }
  } else if (session.grant || (matches_command && endpoint->status == Endpoint::FAILED)) {
    stop_vision("VISION_FAILED");
  }

  if (vision_) {
    vision_command_.authorization_epoch = vision_->grant;
    vision_command_.stamp = now();
    vision_command_publisher_->publish(vision_command_);
  }
  publish_vision();
}

void TaskExecutor::publish_vision()
{
  const auto endpoint_fresh = fresh(vision_endpoint_, endpoint_timeout);
  vision_view_.available_vision_ids.clear();
  if (endpoint_fresh) {
    for (const auto id : vision_endpoint_->message.available_vision_ids) {
      if (id && id <= max_vision_id) {
        vision_view_.available_vision_ids.push_back(id);
      }
    }
    auto & ids = vision_view_.available_vision_ids;
    std::sort(ids.begin(), ids.end());
    ids.erase(std::unique(ids.begin(), ids.end()), ids.end());
  }
  vision_view_.available = endpoint_fresh && !vision_view_.available_vision_ids.empty();
  vision_view_.current_vision_id = vision_ ? vision_->current : 0;
  vision_view_.target_vision_id = vision_ ? vision_->target : 0;
  vision_view_.phase = vision_view_.available ? "IDLE" : "UNAVAILABLE";
  if (vision_) {
    switch (vision_->phase) {
      case VisionPhase::STOPPING: vision_view_.phase = "STOPPING"; break;
      case VisionPhase::WAITING_STANDSTILL: vision_view_.phase = "WAITING_STANDSTILL"; break;
      case VisionPhase::STARTING: vision_view_.phase = "STARTING"; break;
      case VisionPhase::RUNNING: vision_view_.phase = "RUNNING"; break;
    }
  }
  // An input lock is run-local telemetry, never an operation failure or a new grant.
  vision_view_.input_error_code.clear();
  if (vision_ && vision_->phase == VisionPhase::RUNNING && endpoint_fresh) {
    const auto & input = vision_endpoint_->message;
    if (input.input_locked && input.status == msg::VisionEndpoint::READY &&
      input.endpoint_id == vision_->endpoint_id && input.controller_id == vision_command_.controller_id &&
      input.generation == vision_command_.generation && input.vision_id == vision_->current &&
      input.vision_id == vision_->target && input.vision_id == vision_command_.vision_id)
    {
      vision_view_.input_error_code = "INPUT_TIMEOUT";
    }
  }
  vision_view_.stamp = now();
  vision_view_publisher_->publish(vision_view_);
}
}
