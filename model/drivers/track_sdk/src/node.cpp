#include "track_sdk/node.hpp"

#include <algorithm>
#include <array>
#include <cerrno>
#include <cmath>
#include <numbers>
#include <stdexcept>

#include <fcntl.h>
#include <poll.h>
#include <termios.h>
#include <unistd.h>

#include "odom_all_model/odometry.hpp"
#include "rcl_interfaces/msg/parameter_descriptor.hpp"

namespace track_sdk
{
namespace
{
using namespace std::chrono_literals;
constexpr auto state_timeout = 100ms;
constexpr auto heartbeat_timeout = 3s;
constexpr auto short_batch_limit = 40ms;

bool bit(unsigned bits, unsigned index)
{
  return (bits & (1u << index)) != 0;
}

bool wheels_valid(const State & state)
{
  return (state.measurement_valid & 3) == 3 && std::isfinite(state.left) &&
         std::isfinite(state.right);
}

bool same_drive_safety(const State & previous, const State & current)
{
  return previous.safety_state == current.safety_state &&
         previous.safety_valid == current.safety_valid &&
         previous.fault_state == current.fault_state &&
         previous.fault_valid == current.fault_valid &&
         wheels_valid(previous) == wheels_valid(current);
}

speed_t serial_speed(int baud)
{
  switch (baud) {
    case 115200: return B115200;
    case 230400: return B230400;
    case 460800: return B460800;
    case 921600: return B921600;
    default: throw std::invalid_argument("unsupported serial baud rate");
  }
}
}

Driver::Driver()
: Node("track_sdk")
{
  rcl_interfaces::msg::ParameterDescriptor fixed;
  fixed.read_only = true;
  const auto param = [this, &fixed](const char * name, auto value) {
      return declare_parameter(name, value, fixed);
    };
  device_ = param("serial_device", std::string{});
  baud_ = param("baud_rate", int64_t{115200});
  serial_speed(baud_);
  const auto model = param("model_code", int64_t{0});
  const auto physical_config = param("body_estop_configured", int64_t{-1});
  if (model < 0 || model > UINT32_MAX || physical_config < -1 || physical_config > 1) {
    throw std::invalid_argument("invalid model_code or body_estop_configured");
  }
  model_ = static_cast<uint32_t>(model);
  physical_config_ = static_cast<int>(physical_config);
  const auto radius = param("wheel_radius_m", 0.0);
  const auto track = param("wheel_track_m", 0.0);
  if (radius != 0.0 || track != 0.0) {
    drive_.emplace(odom_all_model::DifferentialDriveParams{radius, track});
  }
  acceleration_scale_ = param("accel_lsb_per_g", 0.0);
  angular_scale_ = param("gyro_lsb_per_deg_s", 0.0);
  standstill_limit_ = param("standstill_wheel_rad_s", 0.02);
  odom_frame_ = param("odom_frame", std::string("odom"));
  base_frame_ = param("base_frame", std::string("base_link"));
  imu_frame_ = param("imu_frame", std::string{});
  if (!std::isfinite(standstill_limit_) || standstill_limit_ <= 0 || odom_frame_.empty() ||
    base_frame_.empty() || base_frame_ == odom_frame_ ||
    !std::isfinite(acceleration_scale_) || acceleration_scale_ < 0 ||
    !std::isfinite(angular_scale_) || angular_scale_ < 0)
  {
    throw std::invalid_argument("invalid frame, standstill threshold or IMU scale");
  }
  if (device_.empty()) {
    RCLCPP_WARN(get_logger(), "No serial device configured. Motion remains disabled.");
  }
  safety_pub_ = create_publisher<Safety>("/control/drive_safety", rclcpp::QoS(10));
  odometry_pub_ = create_publisher<nav_msgs::msg::Odometry>("/odom", rclcpp::QoS(10));
  imu_pub_ = create_publisher<sensor_msgs::msg::Imu>("~/imu", rclcpp::SensorDataQoS());
  diagnostic_pub_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>("/diagnostics", 10);
  tf_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
  const auto latest = rclcpp::QoS(1).reliable().durability_volatile();
  status_sub_ = create_subscription<Status>("/control/arbiter_status", latest,
      [this](Status::ConstSharedPtr status) {status_ = std::move(status);});
  command_sub_ = create_subscription<Twist>("/control/cmd_vel", latest,
      [this](Twist::ConstSharedPtr command) {command_ = std::move(command);});
  timer_ = create_wall_timer(5ms, [this] {poll();});
}

Driver::~Driver()
{
  if (fd_ >= 0) {
    close(fd_);
  }
}

void Driver::open_serial(Clock::time_point time)
{
  if (device_.empty() || time < retry_at_) {
    return;
  }
  retry_at_ = time + 1s;
  fd_ = open(device_.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
  if (fd_ < 0) {
    return;
  }
  termios options{};
  if (tcgetattr(fd_, &options) != 0) {
    disconnect();
    return;
  }
  cfmakeraw(&options);
  options.c_cflag |= CLOCAL | CREAD;
  options.c_cflag &= ~(CRTSCTS | CSTOPB);
  options.c_cc[VMIN] = 0;
  options.c_cc[VTIME] = 0;
  const auto speed = serial_speed(baud_);
  if (cfsetispeed(&options, speed) != 0 || cfsetospeed(&options, speed) != 0 ||
    tcsetattr(fd_, TCSANOW, &options) != 0 || tcflush(fd_, TCIOFLUSH) != 0)
  {
    disconnect();
    return;
  }
  RCLCPP_INFO(get_logger(), "Opened chassis serial device %s", device_.c_str());
}

void Driver::reset_samples()
{
  state_sequence_.reset();
  odometry_at_.reset();
  state_at_ = {};
  command_.reset();
  was_permitted_ = false;
  transmitting_ = false;
  if (status_) {
    epoch_floor_ = std::max(epoch_floor_, status_->lease_epoch);
  }
  if (fd_ >= 0) {
    tcflush(fd_, TCOFLUSH);
  }
}

void Driver::disconnect()
{
  if (fd_ >= 0) {
    ++serial_disconnects_;
    close(fd_);
    fd_ = -1;
  }
  parser_ = {};
  generation_.reset();
  retired_.clear();
  heartbeat_sequence_.reset();
  heartbeat_at_ = {};
  reset_samples();
}

void Driver::handle_heartbeat(const Frame & frame, Clock::time_point time)
{
  const auto next = generation(frame);
  if (next >> 32 == 0 || retired_.contains(next)) {
    return;
  }
  if (generation_ == next && heartbeat_sequence_ && !newer(frame.sequence, *heartbeat_sequence_)) {
    return;
  }
  if (generation_ != next) {
    if (generation_) {
      retired_.insert(*generation_);
    }
    reset_samples();
    generation_ = next;
  }
  heartbeat_sequence_ = frame.sequence;
  heartbeat_at_ = time;
}

bool Driver::handle_state(const Frame & frame, Clock::time_point time)
{
  if (!generation_ || time - heartbeat_at_ >= heartbeat_timeout) {
    ++rejected_no_heartbeat_;
    return false;
  }
  if (state_sequence_ && !newer(frame.sequence, *state_sequence_)) {
    ++rejected_sequence_;
    return false;
  }
  if (state_sequence_ && static_cast<uint16_t>(frame.sequence - *state_sequence_) != 1) {
    missing_sequences_ += static_cast<uint16_t>(frame.sequence - *state_sequence_) - 1u;
    odometry_at_.reset();
  }
  state_sequence_ = frame.sequence;
  state_ = decode_state(frame);
  state_at_ = time;
  return true;
}

Driver::Safety Driver::safety(Clock::time_point time, const rclcpp::Time & stamp) const
{
  Safety feedback;
  feedback.stamp = stamp;
  feedback.board_feedback = true;
  feedback.body_estop_config_known = physical_config_ >= 0;
  feedback.body_estop_configured = physical_config_ == 1;
  feedback.board_online = generation_ && time - heartbeat_at_ < heartbeat_timeout;
  feedback.state_fresh = feedback.board_online && time - state_at_ < state_timeout;
  if (feedback.state_fresh) {
    feedback.stamp = state_stamp_;
  }
  if (!feedback.state_fresh || model_ == 0 || (*generation_ >> 32) != model_) {
    return feedback;
  }
  feedback.mode_valid = bit(state_.safety_valid, 2);
  feedback.automatic_mode = feedback.mode_valid && bit(state_.safety_state, 2);
  feedback.remote_estop_valid = bit(state_.safety_valid, 0);
  feedback.remote_estop = feedback.remote_estop_valid && bit(state_.safety_state, 0);
  feedback.body_estop_valid = physical_config_ != 0 && bit(state_.safety_valid, 1);
  feedback.body_estop = feedback.body_estop_valid && bit(state_.safety_state, 1);
  feedback.emergency_stop = feedback.remote_estop || feedback.body_estop;
  feedback.standstill_valid = wheels_valid(state_);
  feedback.standstill = feedback.standstill_valid && std::abs(state_.left) <= standstill_limit_ &&
    std::abs(state_.right) <= standstill_limit_;
  constexpr unsigned critical_faults = 0x63;  // CAN timeouts, bus-off and bus voltage
  constexpr unsigned required_chassis_faults = 0x23;  // Left/right CAN timeouts and bus-off
  feedback.chassis_fault = (state_.fault_state & state_.fault_valid & critical_faults) != 0;
  feedback.chassis_fault_valid = feedback.chassis_fault ||
    (wheels_valid(state_) && (state_.fault_valid & required_chassis_faults) == required_chassis_faults);
  const bool sources_known = feedback.remote_estop_valid &&
    (physical_config_ == 0 || (physical_config_ == 1 && feedback.body_estop_valid));
  feedback.healthy = drive_.has_value() && feedback.standstill_valid && feedback.mode_valid &&
    sources_known && !feedback.chassis_fault;
  return feedback;
}

void Driver::publish_motion(Clock::time_point time, const rclcpp::Time & stamp)
{
  if (!generation_ || (*generation_ >> 32) != model_ || model_ == 0) {
    return;
  }
  if (drive_ && wheels_valid(state_)) {
    const auto twist = drive_->forward({state_.left, state_.right});
    if (odometry_at_ && time > *odometry_at_ && time - *odometry_at_ < state_timeout) {
      const auto dt = std::chrono::duration<double>(time - *odometry_at_).count();
      pose_ = odom_all_model::integrate_odometry(pose_, twist, dt);
    }
    odometry_at_ = time;
    nav_msgs::msg::Odometry odom;
    odom.header.stamp = stamp;
    odom.header.frame_id = odom_frame_;
    odom.child_frame_id = base_frame_;
    odom.pose.pose.position.x = pose_.x;
    odom.pose.pose.position.y = pose_.y;
    odom.pose.pose.orientation.z = std::sin(pose_.yaw / 2.0);
    odom.pose.pose.orientation.w = std::cos(pose_.yaw / 2.0);
    odom.twist.twist.linear.x = twist.vx;
    odom.twist.twist.angular.z = twist.wz;
    // Conservative placeholders until the track geometry and slip are measured.
    odom.pose.covariance = {1., 0., 0., 0., 0., 0., 0., 1., 0., 0., 0., 0.,
      0., 0., 1.e6, 0., 0., 0., 0., 0., 0., 1.e6, 0., 0.,
      0., 0., 0., 0., 1.e6, 0., 0., 0., 0., 0., 0., 1.};
    odom.twist.covariance = odom.pose.covariance;
    odom.twist.covariance[7] = 1.e6;  // Wheel feedback cannot observe lateral velocity.
    geometry_msgs::msg::TransformStamped transform;
    transform.header = odom.header;
    transform.child_frame_id = odom.child_frame_id;
    transform.transform.translation.x = pose_.x;
    transform.transform.translation.y = pose_.y;
    transform.transform.rotation = odom.pose.pose.orientation;
    odometry_pub_->publish(odom);
    tf_->sendTransform(transform);
  } else {
    odometry_at_.reset();
  }

  const bool accel = acceleration_scale_ > 0 && bit(state_.measurement_valid, 2) &&
    !bit(state_.fault_state & state_.fault_valid, 2);
  const bool gyro = angular_scale_ > 0 && bit(state_.measurement_valid, 3) &&
    !bit(state_.fault_state & state_.fault_valid, 3);
  if (imu_frame_.empty() || (!accel && !gyro)) {
    return;
  }
  sensor_msgs::msg::Imu imu;
  imu.header.stamp = stamp;
  imu.header.frame_id = imu_frame_;
  imu.orientation_covariance[0] = -1;
  imu.linear_acceleration_covariance[0] = accel ? 0 : -1;
  imu.angular_velocity_covariance[0] = gyro ? 0 : -1;
  const auto fill = [](auto & target, const auto & raw, double scale) {
      target.x = raw[0] * scale;
      target.y = raw[1] * scale;
      target.z = raw[2] * scale;
    };
  if (accel) {
    fill(imu.linear_acceleration, state_.acceleration, 9.80665 / acceleration_scale_);
  }
  if (gyro) {
    fill(imu.angular_velocity, state_.gyro, std::numbers::pi / (180.0 * angular_scale_));
  }
  imu_pub_->publish(imu);
}

void Driver::publish_diagnostics(const Safety & feedback)
{
  using Diagnostic = diagnostic_msgs::msg::DiagnosticStatus;
  Diagnostic diagnostic;
  diagnostic.name = "track_sdk/serial";
  diagnostic.hardware_id = "STM32";
  const bool matches = generation_ && model_ != 0 && (*generation_ >> 32) == model_;
  diagnostic.level = feedback.healthy ? Diagnostic::OK : Diagnostic::WARN;
  diagnostic.message = !feedback.board_online ? "BOARD_OFFLINE" :
    !matches ? "MODEL_UNCONFIRMED_OR_MISMATCH" : !feedback.state_fresh ? "STATE_STALE" :
    feedback.healthy ? "FEEDBACK_READY" : "FEEDBACK_INCOMPLETE";
  const auto field = [&diagnostic](std::string key, std::string value) {
      diagnostic_msgs::msg::KeyValue item;
      item.key = std::move(key);
      item.value = std::move(value);
      diagnostic.values.push_back(std::move(item));
    };
  for (const auto & [name, count] : {
      std::pair{"state_accepted_samples", accepted_states_},
      std::pair{"state_missing_sequences", missing_sequences_},
      std::pair{"state_reject_sequence", rejected_sequence_},
      std::pair{"state_reject_no_heartbeat", rejected_no_heartbeat_},
      std::pair{"state_retained_batch_events", retained_batches_},
      std::pair{"state_reject_batch_events", rejected_batches_},
      std::pair{"serial_saturated_read_events", saturated_reads_},
      std::pair{"state_timeout_events", state_timeouts_},
      std::pair{"heartbeat_timeout_events", heartbeat_timeouts_},
      std::pair{"serial_disconnect_events", serial_disconnects_},
      std::pair{"frame_reject_prefix", parse_rejects_.prefix},
      std::pair{"frame_reject_partial_timeout", parse_rejects_.timed_out},
      std::pair{"frame_reject_crc", parse_rejects_.crc}})
  {
    field(name, std::to_string(count));
  }
  field("max_fresh_state_interval_us_in_period", std::to_string(max_state_interval_us_));
  max_state_interval_us_ = 0;
  if (feedback.board_online) {
    field("board_generation", std::to_string(*generation_));
  }
  if (feedback.state_fresh && matches) {
    const auto measured = [this, &field](const char * name, unsigned valid, int value) {
        field(name, bit(state_.measurement_valid, valid) ? std::to_string(value) : "unknown");
      };
    measured("battery_mv", 4, state_.battery_mv);
    measured("left_current_raw", 5, state_.left_current);
    measured("right_current_raw", 6, state_.right_current);
    measured("left_temperature_c", 7, state_.left_temperature);
    measured("right_temperature_c", 8, state_.right_temperature);
    field("fault_state", std::to_string(state_.fault_state & state_.fault_valid));
    field("fault_valid", std::to_string(state_.fault_valid));
  }
  diagnostic_msgs::msg::DiagnosticArray array;
  array.header.stamp = feedback.stamp;
  array.status.push_back(std::move(diagnostic));
  diagnostic_pub_->publish(array);
}

bool Driver::send(float forward, float yaw)
{
  const auto bytes = track_sdk::command(command_sequence_, forward, yaw);
  const auto count = write(fd_, bytes.data(), bytes.size());
  if (count == static_cast<ssize_t>(bytes.size())) {
    ++command_sequence_;
    return true;
  }
  if (count < 0 && (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR)) {
    return false;
  }
  disconnect();
  return false;
}

void Driver::update_command(const Safety & feedback, const rclcpp::Time & stamp)
{
  const auto time = stamp.nanoseconds();
  const bool board_permits = feedback.healthy && feedback.automatic_mode && !feedback.emergency_stop;
  if (!board_permits) {
    if (status_) {
      epoch_floor_ = std::max(epoch_floor_, status_->lease_epoch);
    }
    was_permitted_ = false;
  } else if (!was_permitted_) {
    permit_stamp_ = time;
    was_permitted_ = true;
  }
  const auto sample = command_ ? rclcpp::Time(command_->header.stamp).nanoseconds() : 0;
  const bool approved = board_permits && status_ && command_ &&
    status_->stamp == command_->header.stamp && status_->state == Status::DRIVING &&
    status_->source != 0 && status_->drive_healthy && status_->health_fresh &&
    !status_->estop_active && !status_->estop_latched && status_->lease_epoch > epoch_floor_ &&
    command_->header.frame_id == base_frame_ && sample > permit_stamp_ &&
    sample <= time && time - sample < 100000000 &&
    std::isfinite(command_->twist.linear.x) && std::isfinite(command_->twist.angular.z) &&
    command_->twist.linear.x >= -0.25 && command_->twist.linear.x <= 0.50 &&
    std::abs(command_->twist.angular.z) <= 1.0;
  if (!approved) {
    // Paired topics may reach the executor on different polls. Wait for the pair
    // while the last transmitted sample is still fresh and the grant still holds.
    if (board_permits && transmitting_ && status_ && status_->state == Status::DRIVING &&
      status_->lease_epoch > epoch_floor_ && time >= sent_stamp_ && time - sent_stamp_ < 100000000)
    {
      return;
    }
    if (transmitting_) {
      tcflush(fd_, TCOFLUSH);
      if (feedback.automatic_mode && fd_ >= 0) {
        send(0, 0);
      }
      transmitting_ = false;
    }
    return;
  }
  if (sample > sent_stamp_) {
    sent_stamp_ = sample;
    transmitting_ = send(static_cast<float>(command_->twist.linear.x),
      static_cast<float>(command_->twist.angular.z));
  }
}

void Driver::poll()
{
  const auto time = Clock::now();
  const auto stamp = now();
  if (last_poll_stamp_ && stamp.nanoseconds() < last_poll_stamp_) {
    reset_samples();
    status_.reset();
    sent_stamp_ = 0;
  }
  last_poll_stamp_ = stamp.nanoseconds();
  if (fd_ < 0) {
    open_serial(time);
  }
  if (fd_ >= 0 && generation_ && time - heartbeat_at_ >= heartbeat_timeout) {
    ++heartbeat_timeouts_;
    disconnect();
  }
  const bool state_expired = fd_ >= 0 && state_sequence_ && time - state_at_ >= state_timeout;
  if (state_expired) {
    ++state_timeouts_;
    reset_samples();
    parser_ = {};
    tcflush(fd_, TCIFLUSH);
  }
  const auto previous_state_at = state_at_;
  if (fd_ >= 0 && !state_expired) {
    pollfd ready{fd_, POLLIN, 0};
    if (::poll(&ready, 1, 0) < 0 || (ready.revents & (POLLERR | POLLHUP | POLLNVAL))) {
      disconnect();
    } else {
      std::array<uint8_t, 1024> bytes;
      const auto count = read(fd_, bytes.data(), bytes.size());
      if (count < 0 && errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR) {
        disconnect();
      } else {
        auto frames = parser_.read(std::span(bytes).first(count > 0 ? count : 0), time,
            parse_rejects_);
        size_t states = 0;
        bool stable_batch = previous_state_at != Clock::time_point{} &&
          time - previous_state_at <= short_batch_limit;
        for (const auto & frame : frames) {
          if (frame.type == heartbeat_type) {
            const auto previous = generation_;
            handle_heartbeat(frame, time);
            if (previous && previous != generation_) {
              parser_ = {};
              tcflush(fd_, TCIFLUSH);
              break;
            }
          } else {
            const auto previous = state_;
            const auto sequence = state_sequence_;
            if (handle_state(frame, time) && ++states > 1) {
              stable_batch = stable_batch && sequence &&
                static_cast<uint16_t>(frame.sequence - *sequence) == 1 &&
                same_drive_safety(previous, state_);
            }
          }
        }
        if (states > 1) {
          // Keep short and consistent status bursts without integrating across the queue.
          odometry_at_.reset();
        }
        const bool reject_batch = states > 1 && (!stable_batch || states > 4);
        const bool saturated = count == static_cast<ssize_t>(bytes.size());
        rejected_batches_ += reject_batch;
        saturated_reads_ += saturated;
        if (reject_batch || saturated) {
          reset_samples();
          tcflush(fd_, TCIFLUSH);
        } else if (states > 1) {
          ++retained_batches_;
        }
      }
    }
  }
  if (state_at_ != previous_state_at && state_at_ != Clock::time_point{}) {
    state_stamp_ = stamp;
  }
  auto feedback = safety(time, stamp);
  if (feedback.state_fresh && state_at_ != previous_state_at) {
    ++accepted_states_;
    if (previous_state_at != Clock::time_point{} && time > previous_state_at) {
      const auto interval = std::chrono::duration_cast<std::chrono::microseconds>(
        time - previous_state_at).count();
      max_state_interval_us_ = std::max(max_state_interval_us_, interval);
    }
  }
  if (!feedback.state_fresh) {
    odometry_at_.reset();
  }
  if (fd_ >= 0) {
    update_command(feedback, stamp);
  }
  if (feedback.state_fresh && state_at_ != previous_state_at) {
    publish_motion(time, stamp);
  }
  safety_pub_->publish(feedback);
  if (time >= diagnostics_at_) {
    diagnostics_at_ = time + 1s;
    publish_diagnostics(feedback);
  }
}
}

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<track_sdk::Driver>());
  rclcpp::shutdown();
}
