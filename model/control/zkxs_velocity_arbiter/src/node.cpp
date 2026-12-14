#include "zkxs_velocity_arbiter/node.hpp"

#include <chrono>
#include <stdexcept>

#include "rcl_interfaces/msg/parameter_descriptor.hpp"

namespace zkxs_velocity_arbiter
{
namespace
{
rcl_interfaces::msg::ParameterDescriptor read_only()
{
  rcl_interfaces::msg::ParameterDescriptor descriptor;
  descriptor.read_only = true;
  return descriptor;
}

Nanoseconds timestamp(const builtin_interfaces::msg::Time & stamp)
{
  if (stamp.sec < 0 || stamp.nanosec >= 1000000000) {
    return 0;
  }
  return int64_t{stamp.sec} * 1000000000 + stamp.nanosec;
}
}

ArbiterNode::ArbiterNode()
: Node("zkxs_velocity_arbiter"), arbiter_(parameters()),
  base_frame_(declare_parameter("base_frame", std::string("base_link"), read_only()))
{
  const auto publish_hz = declare_parameter("publish_hz", int64_t{50}, read_only());
  if (publish_hz < 10 || publish_hz > 200 || base_frame_.empty()) {
    throw std::invalid_argument("publish_hz must be 10–200 and base_frame must be set");
  }
  const auto latest = rclcpp::QoS(1).reliable().durability_volatile();
  const auto velocity = rclcpp::QoS(1).best_effort().durability_volatile();
  output_ = create_publisher<Twist>("/control/cmd_vel", latest);
  status_ = create_publisher<msg::ArbiterStatus>("/control/arbiter_status", latest);
  nav_ = create_subscription<Twist>(
    "/navigation/cmd_vel", velocity, [this](Twist::ConstSharedPtr message) {
      arbiter_.command(sample_time(), Source::navigation, decode(*message));
    });
  planned_nav_ = create_subscription<Twist>(
    "/navigation/guarded_cmd_vel", latest, [this](Twist::ConstSharedPtr message) {
      arbiter_.command(sample_time(), Source::navigation, decode(*message), NavigationCommand::planned);
    });
  recovery_ = create_subscription<Twist>(
    "/navigation/recovery_cmd_vel", velocity, [this](Twist::ConstSharedPtr message) {
      arbiter_.command(sample_time(), Source::navigation, decode(*message), NavigationCommand::recovery);
    });
  const auto direct = [this, &velocity](const char * topic, Source source) {
      return create_subscription<msg::AuthorizedTwist>(
        topic, velocity, [this, source](msg::AuthorizedTwist::ConstSharedPtr message) {
          arbiter_.command(sample_time(), source,
            decode(message->command, message->lease_epoch, message->seq, message->deadman));
        });
    };
  vision_ = direct("/vision/cmd_vel", Source::vision);
  teleop_ = direct("/teleop/cmd_vel", Source::teleop);
  health_ = create_subscription<msg::DriveSafety>(
    "/control/drive_safety", rclcpp::QoS(10).reliable().durability_volatile(),
    [this](msg::DriveSafety::ConstSharedPtr message) {
      const bool automatic = !message->board_feedback ||
        (message->mode_valid && message->automatic_mode && !message->parking_mode);
      const auto sources = (message->remote_estop_valid && message->remote_estop ? 1 : 0) |
        (message->body_estop_valid && message->body_estop ? 2 : 0);
      const bool valid = !message->board_feedback || (message->board_online &&
        message->state_fresh && message->mode_valid && message->standstill_valid &&
        message->remote_estop_valid && message->body_estop_config_known &&
        (!message->body_estop_configured || message->body_estop_valid) &&
        !(message->automatic_mode && message->parking_mode));
      if (!valid || !automatic || !message->healthy || sources || message->emergency_stop) {
        continue_until_ns_ = 0;
      }
      arbiter_.health(sample_time(), timestamp(message->stamp), message->healthy && valid,
        message->emergency_stop, message->standstill, sources, automatic,
        message->board_feedback && valid && !automatic && message->healthy &&
        !message->emergency_stop && !sources, message->parking_mode);
    });
  auth_ = create_subscription<msg::SpeedAuthorization>(
    "/control/speed_authorization", latest, [this](msg::SpeedAuthorization::ConstSharedPtr message) {
      const auto time = sample_time();
      if (message->continue_estop_generation != 0) {
        const auto current = arbiter_.tick(time);
        const auto stamp = timestamp(message->stamp);
        if (message->source != msg::SpeedAuthorization::NAVIGATION ||
          !message->handoff_complete || message->lease_epoch < current.epoch ||
          message->continue_estop_generation != current.estop_generation ||
          stamp <= 0 || stamp > time.ros || time.ros - stamp >= 100000000 ||
          current.estop_latched || current.estop_active || continue_request_id_.empty())
        {
          return;
        }
      }
      arbiter_.authorize(time, timestamp(message->stamp), message->lease_epoch,
        static_cast<Source>(message->source), message->handoff_complete);
    });
  reset_ = create_service<Reset>(
    "/control/reset_estop",
    [this](Reset::Request::SharedPtr, Reset::Response::SharedPtr response) {
      response->success = arbiter_.reset_estop(sample_time());
      response->message = response->success ?
        "Reset accepted. A higher authorization epoch and a new command are required." :
        "Reset requires a latched stop and fresh healthy, released, standstill feedback.";
    });
  checked_reset_ = create_service<srv::ResetEstop>(
    "/control/reset_estop_checked",
    [this](srv::ResetEstop::Request::SharedPtr request,
      srv::ResetEstop::Response::SharedPtr response) {
      const auto stamp = sample_time();
      const auto before = status_message(stamp, arbiter_.tick(stamp));
      const auto error = arbiter_.reset_estop_checked(
        stamp, request->expected_estop_generation, request->clear_app_soft);
      if (!error) {
        if (before.app_soft_estop_active && before.continue_until_ns > stamp.steady &&
          request->clear_app_soft && !request->continue_request_id.empty())
        {
          continue_request_id_ = request->continue_request_id;
        } else {
          continue_until_ns_ = 0;
        }
      }
      response->success = !error;
      response->error_code = error ? error : "";
      response->status = status_message(stamp, arbiter_.tick(stamp));
      status_->publish(response->status);
    });
  soft_estop_ = create_service<srv::SetSoftEstop>(
    "/control/set_soft_estop",
    [this](srv::SetSoftEstop::Request::SharedPtr request,
      srv::SetSoftEstop::Response::SharedPtr response) {
      const auto stamp = sample_time();
      const auto before = arbiter_.tick(stamp);
      const auto error = arbiter_.set_soft_estop(stamp, request->active,
        request->expected_estop_generation);
      if (!error) {
        continue_request_id_.clear();
        soft_generation_ = arbiter_.tick(stamp).estop_generation;
        continue_until_ns_ = !before.estop_latched && !before.estop_active &&
          before.health_fresh && before.drive_healthy &&
          request->continue_until_ns > stamp.steady &&
          request->continue_until_ns - stamp.steady <= 3000000000LL ?
          request->continue_until_ns : 0;
      }
      response->success = !error;
      response->error_code = error ? error : "";
      response->status = status_message(stamp, arbiter_.tick(stamp));
      status_->publish(response->status);
    });
  timer_ = create_wall_timer(
    std::chrono::nanoseconds(1000000000 / publish_hz), [this] {publish();});
}

Limits ArbiterNode::parameters()
{
  const auto duration = [this](const char * name, int64_t default_value) {
      const auto ms = declare_parameter(name, default_value, read_only());
      if (ms < 0 || ms > 10000) {
        throw std::invalid_argument(std::string(name) + " must be between 0 and 10000 ms");
      }
      return ms * 1000000;
    };
  return {
    duration("authorization_timeout_ms", 250), duration("health_timeout_ms", 250),
    duration("command_timeout_ms", 200),
    duration("max_future_ms", 25), duration("stop_dwell_ms", 150),
    declare_parameter("max_forward_mps", 0.50, read_only()),
    declare_parameter("max_reverse_mps", 0.25, read_only()),
    declare_parameter("max_yaw_rad_s", 1.00, read_only()),
    declare_parameter("vision_forward_mps", 0.15, read_only()),
    declare_parameter("vision_reverse_mps", 0.0, read_only()),
    declare_parameter("vision_yaw_rad_s", 0.40, read_only()),
    declare_parameter("teleop_forward_mps", 0.25, read_only()),
    declare_parameter("teleop_reverse_mps", 0.15, read_only()),
    declare_parameter("teleop_yaw_rad_s", 0.50, read_only()),
    duration("navigation_first_command_timeout_ms", 5000),
    duration("vision_first_command_timeout_ms", 5000),
    declare_parameter("planned_reverse_speed_mps", 0.12, read_only()),
    declare_parameter("planned_reverse_yaw_rad_s", 1.0, read_only())};
}

Time ArbiterNode::sample_time()
{
  const auto steady = std::chrono::steady_clock::now().time_since_epoch();
  return {std::chrono::duration_cast<std::chrono::nanoseconds>(steady).count(), now().nanoseconds()};
}

Command ArbiterNode::decode(const Twist & message, uint64_t epoch, uint64_t seq, bool deadman)
{
  const auto & linear = message.twist.linear;
  const auto & angular = message.twist.angular;
  return {timestamp(message.header.stamp), {linear.x, linear.y, linear.z,
      angular.x, angular.y, angular.z}, epoch, seq, deadman,
    message.header.frame_id.empty() || message.header.frame_id == base_frame_};
}

void ArbiterNode::publish()
{
  const auto stamp = sample_time();
  const auto result = arbiter_.tick(stamp);
  Twist message;
  message.header.stamp = rclcpp::Time(stamp.ros, get_clock()->get_clock_type());
  message.header.frame_id = base_frame_;
  message.twist.linear.x = result.velocity.forward;
  message.twist.angular.z = result.velocity.yaw;
  output_->publish(message);
  status_->publish(status_message(stamp, result));
}

msg::ArbiterStatus ArbiterNode::status_message(Time stamp, const Output & result)
{
  msg::ArbiterStatus state;
  state.stamp = rclcpp::Time(stamp.ros, get_clock()->get_clock_type());
  state.state = static_cast<uint8_t>(result.state);
  state.lease_epoch = result.epoch;
  state.source = static_cast<uint8_t>(result.source);
  state.estop_latched = result.estop_latched;
  state.estop_generation = result.estop_generation;
  state.estop_active = result.estop_active;
  state.app_soft_estop_active = arbiter_.soft_estop();
  state.drive_healthy = result.drive_healthy;
  state.health_fresh = result.health_fresh;
  state.standstill_confirmed = result.standstill;
  state.reason = result.reason;
  if (!result.health_fresh || !result.drive_healthy || stamp.steady >= continue_until_ns_ ||
    (result.estop_latched && result.estop_generation != soft_generation_))
  {
    continue_until_ns_ = 0;
  }
  if (continue_until_ns_) {
    state.soft_generation = soft_generation_;
    state.continue_until_ns = continue_until_ns_;
    state.continue_request_id = continue_request_id_;
  }
  return state;
}
}
