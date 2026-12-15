#include "zkxs_task_executor/node.hpp"
#include "zkxs_task_executor/program_manager.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>

namespace zkxs_task_executor
{
namespace
{
using namespace std::chrono_literals;
constexpr auto command_timeout = 200ms;
}

void TaskExecutor::configure_teleop()
{
  if (!declare_parameter("enable_teleop", false)) {
    return;
  }
  teleop_velocity_ = create_publisher<DirectCommand>("/teleop/cmd_vel", rclcpp::SensorDataQoS().keep_last(1));
  teleop_server_ = create_service<srv::Teleop>("~/teleop",
    [this](const srv::Teleop::Request::SharedPtr request, srv::Teleop::Response::SharedPtr response) {
      if (const auto error = teleop_request(*request)) {
        response->error_code = error;
      }
    });
  teleop_timer_ = create_wall_timer(20ms, [this] {tick_teleop();});
}

void TaskExecutor::stop_teleop()
{
  if (!teleop_) {
    return;
  }
  teleop_.reset();
  const auto revoke = allocate_epoch();
  if (revoke) {
    highest_epoch_ = revoke;
    authorize(revoke, Authorization::NONE);
  }
}

void TaskExecutor::tick_teleop()
{
  if (!teleop_) {
    return;
  }
  const auto & session = *teleop_;
  if (Clock::now() >= session.deadline || now().nanoseconds() < last_ros_ns_ ||
    !fresh(lease_, lease_timeout_) || !lease_->message.active ||
    lease_->message.lease_id != session.lease_id || lease_->message.lease_epoch != session.lease_epoch ||
    lease_->message.revision != session.control_revision || lease_->message.principal != session.principal ||
    !fresh(drive_, drive_timeout_) || !drive_->message.healthy || estop() ||
    drive_->message.driver_instance != session.driver ||
    (drive_->message.board_feedback && (!drive_->message.board_online ||
      !drive_->message.state_fresh || !drive_->message.mode_valid ||
      !drive_->message.automatic_mode || drive_->message.parking_mode)) ||
    !fresh(arbiter_, drive_timeout_) || !arbiter_->message.health_fresh || !arbiter_->message.drive_healthy ||
    arbiter_->message.lease_epoch > session.authorization_epoch ||
    (arbiter_->message.lease_epoch == session.authorization_epoch &&
      arbiter_->message.source != Authorization::TELEOP))
  {
    stop_teleop();
    return;
  }
  authorize(session.authorization_epoch, Authorization::TELEOP);
}

const char * TaskExecutor::teleop_request(const srv::Teleop::Request & request)
{
  using Request = srv::Teleop::Request;
  const auto age = now().nanoseconds() - stamp_ns(request.stamp);
  if (request.vehicle_id != vehicle_id_ || request.teleop_id.size() != 36 || age < -25000000 ||
    age >= std::chrono::nanoseconds(command_timeout).count())
  {
    return "INVALID_ARGUMENT";
  }
  tick_teleop();
  if (!fresh(lease_, lease_timeout_) || !lease_->message.active ||
    lease_->message.principal != request.principal || lease_->message.lease_id != request.lease_id ||
    lease_->message.lease_epoch != request.lease_epoch)
  {
    return "LEASE_EXPIRED";
  }
  if (lease_->message.revision != request.expected_revision) {
    return "STALE_REVISION";
  }
  const bool own = teleop_ && teleop_->id == request.teleop_id &&
    teleop_->principal == request.principal && teleop_->lease_epoch == request.lease_epoch;
  if (request.operation == Request::STOP) {
    if (own) {
      stop_teleop();
    }
    return nullptr;
  }
  if (business_ && programs_->busy()) {
    return "PROGRAM_BUSY";
  }
  if (estop()) {
    return "ESTOP_ACTIVE";
  }
  if (request.operation == Request::START) {
    if (own) {
      return request.driver_instance == teleop_->driver ? nullptr : "ID_CONFLICT";
    }
    if (request.lookup_only) {
      return "TELEOP_INACTIVE";
    }
    if (teleop_ || vision_ || attempt_ || (maps_ && maps_->busy())) {
      return "TELEOP_BUSY";
    }
    if (!fresh(drive_, drive_timeout_) || !request.driver_instance ||
      request.driver_instance != drive_->message.driver_instance)
    {
      return "NOT_READY";
    }
    if (storage_failed_ || recovery_required_ || !stopped() ||
      (drive_->message.board_feedback && (!drive_->message.board_online ||
        !drive_->message.state_fresh || !drive_->message.mode_valid ||
        !drive_->message.automatic_mode || drive_->message.parking_mode)) ||
      !fresh(arbiter_, drive_timeout_) || !arbiter_->message.health_fresh ||
      !arbiter_->message.standstill_confirmed || arbiter_->message.state != Arbiter::LOCKED ||
      arbiter_->message.source != Authorization::NONE || !allocate_epoch())
    {
      return "NOT_READY";
    }
    highest_epoch_ = allocate_epoch();
    teleop_.emplace(TeleopSession{request.teleop_id, request.principal, request.lease_id,
        request.lease_epoch, request.expected_revision, highest_epoch_, 0, 0., 0., 0.,
        request.driver_instance,
        Clock::now() + command_timeout});
    authorize(highest_epoch_, Authorization::TELEOP);
    return nullptr;
  }
  if (request.operation != Request::COMMAND || !request.sequence ||
    !std::isfinite(request.linear_x_mps) || !std::isfinite(request.linear_y_mps) ||
    !std::isfinite(request.angular_z_radps))
  {
    return "INVALID_ARGUMENT";
  }
  if (!own) {
    return "TELEOP_INACTIVE";
  }
  auto & session = *teleop_;
  if (request.driver_instance != session.driver) {
    return "TELEOP_INACTIVE";
  }
  if (request.sequence < session.sequence || (!session.sequence && request.sequence != 1)) {
    return "TELEOP_STALE_COMMAND";
  }
  if (request.sequence == session.sequence) {
    return request.linear_x_mps == session.linear && request.linear_y_mps == session.lateral &&
           request.angular_z_radps == session.angular ?
           nullptr : "ID_CONFLICT";
  }
  session.sequence = request.sequence;
  session.linear = request.linear_x_mps;
  session.angular = request.angular_z_radps;
  session.lateral = request.linear_y_mps;
  session.deadline = Clock::now() + command_timeout - std::chrono::nanoseconds(std::max<int64_t>(0, age));
  DirectCommand command;
  command.lease_epoch = session.authorization_epoch;
  command.seq = session.sequence;
  command.deadman = true;
  command.command.header.stamp = request.stamp;
  command.command.header.frame_id = "base_link";
  command.command.twist.linear.x = session.linear;
  command.command.twist.linear.y = session.lateral;
  command.command.twist.angular.z = session.angular;
  teleop_velocity_->publish(command);
  return nullptr;
}
}
