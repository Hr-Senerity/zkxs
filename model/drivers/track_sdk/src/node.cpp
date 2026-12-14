#include "track_sdk/node.hpp"

#include <algorithm>
#include <array>
#include <cerrno>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <deque>
#include <filesystem>
#include <future>
#include <limits>
#include <sstream>
#include <sys/file.h>
#include <numbers>
#include <stdexcept>
#include <utility>

#include <fcntl.h>
#include <poll.h>
#include <termios.h>
#include <unistd.h>

#include "odom_all_model/odometry.hpp"
#include "rcl_interfaces/msg/parameter_descriptor.hpp"
#include "zkxs_velocity_arbiter/msg/speed_authorization.hpp"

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

// 预留号段先持久化再发送。崩溃后跳过整个旧号段，避免重复使用可能已到达 C 板的序号。
class SequenceJournal
{
public:
  using Clock = std::chrono::steady_clock;

  SequenceJournal(std::string path, std::string device)
  : path_(std::move(path)), device_(std::move(device))
  {
    if (!std::filesystem::path(path_).is_absolute() || device_.empty() ||
      device_.find_first_of("\r\n") != std::string::npos)
    {
      throw std::invalid_argument("sequence_state_path must be absolute and require a serial device");
    }
    const auto name = path_ + ".lock";
    lock_ = open(name.c_str(), O_CREAT | O_CLOEXEC | O_RDWR | O_NOFOLLOW, 0600);
    if (lock_ < 0 || flock(lock_, LOCK_EX | LOCK_NB) != 0) {
      if (lock_ >= 0) {
        close(lock_);
      }
      throw std::runtime_error("cannot lock the command sequence journal");
    }
    try {
      load();
    } catch (...) {
      close(lock_);
      throw;
    }
  }

  ~SequenceJournal()
  {
    if (pending_.valid()) {
      pending_.wait();
    }
    close(lock_);
  }

  bool prepare(uint64_t generation, bool for_write)
  {
    if (pending_.valid()) {
      if (pending_.wait_for(0ms) == std::future_status::ready) {
        if (pending_.get()) {
          record_ = staged_;
        } else {
          io_failed_ = true;
        }
      } else if (generation != generation_) {
        return false;
      }
    }
    if (io_failed_) {
      return false;
    }

    if (generation != generation_) {
      generation_ = generation;
      cursor_ = lower_ = 0;
      proof_ = false;
      writes_.clear();
      if (record_ && record_->generation == generation) {
        cursor_ = record_->end;
        lower_ = record_->lower;
      } else if (record_ && (record_->generation >> 32) == (generation >> 32) &&
        generation > record_->generation)
      {
        // 心跳启动计数增加，确认这是新的板端会话。
        cursor_ = 1;
      }
    }
    const bool matching = record_ && record_->generation == generation_;
    if (cursor_ == 0) {
      // 旧心跳不能覆盖较新一代的持久记录。
      if (!record_ && !pending_.valid()) {
        schedule({generation_, 0, 0});
      }
      return false;
    }

    const uint64_t end = matching ? record_->end : 0;
    const uint64_t maximum_end = lower_ + window;
    if (for_write && !pending_.valid() && end < maximum_end &&
      (end <= cursor_ || end - cursor_ <= prefetch))
    {
      schedule({generation_, lower_, std::min(cursor_ + block_size, maximum_end)});
    }
    return !io_failed_ && (for_write ? cursor_ < end : cursor_ < maximum_end);
  }

  uint16_t value() const {return static_cast<uint16_t>(cursor_);}
  bool proven() const {return proof_;}
  void skip() {++cursor_;}
  void forget_pending_frames()
  {
    writes_.clear();
    proof_ = false;
  }

  void sent(Clock::time_point now)
  {
    writes_.emplace_back(cursor_++, now);
    // 只需保留能跨过 CMD 看门狗和接收批次余量的一小段记录。
    if (writes_.size() > 128) {
      writes_.pop_front();
    }
  }

  void observe(uint64_t generation, Clock::time_point at, bool recent)
  {
    if (generation != generation_ || !recent) {
      return;
    }
    // 与 D6 的零速握手使用同一新鲜度边界。收到最近已采纳的反馈时，
    // FIFO 中更早的写入只能作为保守下界，不能直接当作逐帧回执。
    while (!writes_.empty() && writes_.front().second + state_timeout + short_batch_limit <= at) {
      lower_ = std::max(lower_, writes_.front().first);
      writes_.pop_front();
      proof_ = true;
    }
  }

  const char * status() const
  {
    if (io_failed_) {return "SEQUENCE_JOURNAL_IO_ERROR";}
    if (cursor_ == 0) {return "WAITING_FOR_NEW_BOARD_GENERATION";}
    if (!record_ || record_->generation != generation_ || cursor_ >= record_->end) {
      return cursor_ >= lower_ + window ? "SEQUENCE_WINDOW_EXHAUSTED" :
             "WAITING_FOR_DURABLE_SEQUENCE_RESERVATION";
    }
    return proof_ ? "SEQUENCE_CONTINUITY_CONFIRMED" : "WAITING_FOR_SEQUENCE_ZERO_CONFIRMATION";
  }

private:
  struct Record
  {
    uint64_t generation;
    uint64_t lower;
    uint64_t end;
  };
  static constexpr uint64_t block_size = 256;
  static constexpr uint64_t prefetch = 32;
  static constexpr uint64_t window = 32768;  // 上界为开区间，半圈差值无效。

  void load()
  {
    const int fd = open(path_.c_str(), O_RDONLY | O_CLOEXEC | O_NOFOLLOW | O_NONBLOCK);
    if (fd < 0 && errno == ENOENT) {
      return;
    }
    if (fd < 0) {
      throw std::runtime_error("cannot read the command sequence journal");
    }
    std::array<char, 1024> bytes{};
    const auto count = read(fd, bytes.data(), bytes.size());
    close(fd);
    if (count <= 0 || count == static_cast<ssize_t>(bytes.size())) {
      throw std::runtime_error("invalid command sequence journal length");
    }
    std::istringstream input(std::string(bytes.data(), static_cast<std::size_t>(count)));
    std::string version, device, extra;
    Record record{};
    unsigned checksum{};
    if (!std::getline(input, version) || !std::getline(input, device) ||
      version != "track-sdk-sequence-1" || device != device_ ||
      !(input >> record.generation >> record.lower >> record.end >> checksum) || (input >> extra) ||
      checksum != signature(serialize(record)) ||
      (record.generation >> 32) != 0x5A4B00D6u || record.end < record.lower ||
      record.end - record.lower > window || (record.end != 0 && record.end == record.lower) ||
      record.end >= std::numeric_limits<uint64_t>::max() - 2 * window)
    {
      throw std::runtime_error("invalid or foreign command sequence journal");
    }
    record_ = record;
  }

  static bool commit(const std::string & path, const std::string & content)
  {
    const auto parent = std::filesystem::path(path).parent_path();
    const int directory = open(parent.c_str(), O_RDONLY | O_CLOEXEC | O_DIRECTORY);
    if (directory < 0) {
      return false;
    }
    auto temporary = path + ".tmp.XXXXXX";
    const int fd = mkostemp(temporary.data(), O_CLOEXEC);
    if (fd < 0) {
      close(directory);
      return false;
    }
    ssize_t count;
    do {
      count = write(fd, content.data(), content.size());
    } while (count < 0 && errno == EINTR);
    const bool written = count == static_cast<ssize_t>(content.size()) && fdatasync(fd) == 0;
    const bool closed = close(fd) == 0;
    const bool saved = written && closed && rename(temporary.c_str(), path.c_str()) == 0 &&
      fsync(directory) == 0;
    if (!saved) {
      unlink(temporary.c_str());
    }
    close(directory);
    return saved;
  }

  std::string serialize(const Record & record) const
  {
    return "track-sdk-sequence-1\n" + device_ + "\n" +
      std::to_string(record.generation) + " " + std::to_string(record.lower) + " " +
      std::to_string(record.end) + "\n";
  }

  static uint16_t signature(const std::string & text)
  {
    return track_sdk::crc({reinterpret_cast<const uint8_t *>(text.data()), text.size()});
  }

  void schedule(Record next)
  {
    staged_ = next;
    const auto body = serialize(next);
    const auto text = body + std::to_string(signature(body)) + "\n";
    try {
      pending_ = std::async(std::launch::async, &SequenceJournal::commit, path_, text);
    } catch (const std::system_error &) {
      io_failed_ = true;
    }
  }

  std::string path_;
  std::string device_;
  int lock_{-1};
  uint64_t generation_{}, cursor_{}, lower_{};
  bool proof_{}, io_failed_{};
  std::optional<Record> record_;
  Record staged_{};
  std::future<bool> pending_;
  std::deque<std::pair<uint64_t, Clock::time_point>> writes_;
};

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
  const auto sequence_state_path = param("sequence_state_path", std::string{});
  if (!sequence_state_path.empty()) {
    if (model_ != 0x5A4B00D6u) {
      throw std::invalid_argument("sequence_state_path requires a D6 chassis");
    }
    sequence_journal_ = std::make_unique<SequenceJournal>(sequence_state_path, device_);
  }
  physical_config_ = static_cast<int>(physical_config);
  max_pivot_yaw_rad_s_ = param("max_pivot_yaw_rad_s", 1.0);
  if (!std::isfinite(max_pivot_yaw_rad_s_) || max_pivot_yaw_rad_s_ < 1.0 ||
    max_pivot_yaw_rad_s_ > 2.0)
  {
    throw std::invalid_argument("max_pivot_yaw_rad_s must be in [1.0, 2.0]");
  }
  const auto radius = param("wheel_radius_m", 0.0);
  const auto track = param("wheel_track_m", 0.0);
  const auto deadband = param("odom_wheel_deadband_mps", 0.001);
  if (!std::isfinite(deadband) || deadband < 0.0) {
    throw std::invalid_argument("odom_wheel_deadband_mps must be finite and non-negative");
  }
  if (radius != 0.0 || track != 0.0) {
    drive_.emplace(odom_all_model::DifferentialDriveParams{radius, track});
    // Use the same precision as the D6 wheel samples at the inclusive boundary.
    if (deadband / radius > std::numeric_limits<float>::max()) {
      throw std::invalid_argument("odom_wheel_deadband_mps exceeds the wheel feedback range");
    }
    odom_wheel_deadband_rad_s_ = static_cast<float>(deadband / radius);
  }
  nav_forward_limit_ = param("max_navigation_forward_mps", 0.50);
  nav_reverse_limit_ = param("max_navigation_reverse_mps", 0.25);
  nav_moving_yaw_limit_ = param("max_navigation_moving_yaw_rad_s", 1.0);
  const auto max_track_rpm = param("max_navigation_track_rpm", 0.0);
  half_track_ = track / 2.0;
  nav_track_speed_limit_ = max_track_rpm * radius * (2.0 * std::numbers::pi / 60.0);
  if (!std::isfinite(nav_forward_limit_) || nav_forward_limit_ <= 0.0 || nav_forward_limit_ > 1.0 ||
    !std::isfinite(nav_reverse_limit_) || nav_reverse_limit_ <= 0.0 || nav_reverse_limit_ > 0.60 ||
    !std::isfinite(nav_moving_yaw_limit_) || nav_moving_yaw_limit_ <= 0.0 || nav_moving_yaw_limit_ > 2.0 ||
    !std::isfinite(max_track_rpm) || max_track_rpm < 0.0 || max_track_rpm > 450.0 ||
    ((nav_forward_limit_ > 0.50 || nav_reverse_limit_ > 0.25 || nav_moving_yaw_limit_ > 1.0) &&
    (nav_track_speed_limit_ <= 0.0 || half_track_ <= 0.0)))
  {
    throw std::invalid_argument("Invalid navigation limits or missing track geometry and RPM");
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
      [this](Status::ConstSharedPtr status) {
        std::lock_guard lock(exchange_mutex_);
        inbox_.status = std::move(status);
      });
  command_sub_ = create_subscription<Twist>("/control/cmd_vel", latest,
      [this](Twist::ConstSharedPtr command) {
        std::lock_guard lock(exchange_mutex_);
        inbox_.command = std::move(command);
      });
  timer_ = create_wall_timer(5ms, [this] {run();});
  serial_ = std::jthread([this](std::stop_token stop) {serial_loop(stop);});
}

Driver::~Driver()
{
  serial_.request_stop();
  serial_.join();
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
  if (sequence_journal_) {
    sequence_journal_->forget_pending_frames();
  }
  state_sequence_.reset();
  discontinuity_ = true;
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
    discontinuity_ = true;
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
  // STATE bits [3:2] = 00 manual, 01 automatic, 10 park, 11 invalid.
  const bool automatic = bit(state_.safety_state, 2);
  const bool parking = bit(state_.safety_state, 3);
  feedback.mode_valid = bit(state_.safety_valid, 2) && !(automatic && parking);
  feedback.automatic_mode = feedback.mode_valid && automatic;
  feedback.parking_mode = feedback.mode_valid && parking;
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

void Driver::process_motion(const Sample & sample, bool publish)
{
  const auto & state = sample.state;
  const auto & stamp = sample.stamp;
  const auto time = sample.received;
  if (!sample.continuous) {
    odometry_at_.reset();
  }
  if (drive_ && wheels_valid(state)) {
    // Filter only odometry inputs. DriveSafety continues to use raw wheel speeds.
    const float left = std::abs(state.left) <= odom_wheel_deadband_rad_s_ ? 0.0f : state.left;
    const float right = std::abs(state.right) <= odom_wheel_deadband_rad_s_ ? 0.0f : state.right;
    odom_all_model::Twist2D twist{};
    if (left != 0.0f || right != 0.0f) {
      twist = drive_->forward({left, right});
      if (odometry_at_ && time > *odometry_at_ && time - *odometry_at_ < state_timeout) {
        const auto dt = std::chrono::duration<double>(time - *odometry_at_).count();
        pose_ = odom_all_model::integrate_odometry(pose_, twist, dt);
      }
    }
    // Account for stationary time so the first moving sample cannot integrate it.
    odometry_at_ = time;
    if (!publish) {
      return;
    }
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

  const bool accel = acceleration_scale_ > 0 && bit(state.measurement_valid, 2) &&
    !bit(state.fault_state & state.fault_valid, 2);
  const bool gyro = angular_scale_ > 0 && bit(state.measurement_valid, 3) &&
    !bit(state.fault_state & state.fault_valid, 3);
  if (!publish || imu_frame_.empty() || (!accel && !gyro)) {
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
    fill(imu.linear_acceleration, state.acceleration, 9.80665 / acceleration_scale_);
  }
  if (gyro) {
    fill(imu.angular_velocity, state.gyro, std::numbers::pi / (180.0 * angular_scale_));
  }
  imu_pub_->publish(imu);
}

diagnostic_msgs::msg::DiagnosticArray Driver::diagnostics(const Safety & feedback)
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
      std::pair{"serial_command_frames_sent", commands_sent_},
      std::pair{"state_accepted_samples", accepted_states_},
      std::pair{"state_decoded_frames", state_frames_},
      std::pair{"batch_no_recent_predecessor", long_batches_},
      std::pair{"batch_over_four", large_batches_},
      std::pair{"batch_sequence_gap", gap_batches_},
      std::pair{"batch_safety_change", changed_batches_},
      std::pair{"motion_queue_overflow_events", queue_overflows_},
      std::pair{"motion_queue_dropped_samples", dropped_samples_},
      std::pair{"motion_queue_peak_samples", queue_peak_},
      std::pair{"motion_history_only_samples", history_only_.load(std::memory_order_relaxed)},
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
  field("motion_queue_max_backlog_us", std::to_string(max_backlog_us_));
  field("motion_queue_last_overflow_uptime_ms", std::to_string(last_overflow_ms_));
  field("max_fresh_state_interval_us_in_period", std::to_string(max_state_interval_us_));
  field("max_io_interval_us_in_period", std::to_string(max_io_interval_us_));
  max_io_interval_us_ = 0;
  max_state_interval_us_ = 0;
  if (feedback.board_online) {
    field("board_generation", std::to_string(*generation_));
  }
  if (sequence_journal_) {
    field("command_sequence_status", sequence_journal_->status());
  }
  if (feedback.state_fresh && matches) {
    const auto measured = [this, &field](const char * name, unsigned valid, int value) {
        field(name, bit(state_.measurement_valid, valid) ? std::to_string(value) : "unknown");
      };
    field("safety_state_raw", std::to_string(state_.safety_state));
    field("safety_valid_raw", std::to_string(state_.safety_valid));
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
  return array;
}

bool Driver::send(float forward, float yaw)
{
  if (sequence_journal_) {
    if (!generation_ || !sequence_journal_->prepare(*generation_, true)) {
      return false;
    }
    if (!sequence_journal_->proven()) {
      forward = 0.0f;
      yaw = 0.0f;
    }
  }
  const auto sequence = sequence_journal_ ? sequence_journal_->value() : command_sequence_;
  const auto bytes = track_sdk::command(sequence, forward, yaw);
  const auto count = write(fd_, bytes.data(), bytes.size());
  if (count == static_cast<ssize_t>(bytes.size())) {
    ++commands_sent_;
    if (sequence_journal_) {
      sequence_journal_->sent(Clock::now());
    } else {
      ++command_sequence_;
    }
    return true;
  }
  if (count < 0 && (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR)) {
    return false;
  }
  if (count > 0 && sequence_journal_) {
    sequence_journal_->skip();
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
  const bool navigation = status_ &&
    status_->source == zkxs_velocity_arbiter::msg::SpeedAuthorization::NAVIGATION;
  const double forward = command_ ? command_->twist.linear.x : 0.0;
  const double yaw = command_ ? command_->twist.angular.z : 0.0;
  const double yaw_limit = forward == 0.0 ? max_pivot_yaw_rad_s_ :
    (navigation ? nav_moving_yaw_limit_ : 1.0);
  const double reverse_limit = navigation ? nav_reverse_limit_ : 0.25;
  const double forward_limit = navigation ? nav_forward_limit_ : 0.50;
  const bool track_limit_ok = !navigation || nav_track_speed_limit_ == 0.0 ||
    std::abs(forward) + half_track_ * std::abs(yaw) <= nav_track_speed_limit_;
  const bool approved = board_permits && status_ && command_ &&
    status_->stamp == command_->header.stamp && status_->state == Status::DRIVING &&
    status_->source != 0 && status_->drive_healthy && status_->health_fresh &&
    !status_->estop_active && !status_->estop_latched && status_->lease_epoch > epoch_floor_ &&
    command_->header.frame_id == base_frame_ && sample > permit_stamp_ &&
    sample <= time && time - sample < 100000000 &&
    std::isfinite(forward) && std::isfinite(yaw) && forward >= -reverse_limit &&
    forward <= forward_limit && std::abs(yaw) <= yaw_limit && track_limit_ok;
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

void Driver::remember(std::optional<Safety> & event, const Safety & feedback)
{
  // Retain the most restrictive observation until the executor has seen it.
  // A later good sample must not erase an intervening stop.
  const auto priority = [](const Safety & value) {
      if (value.emergency_stop) {return 4;}
      if (value.chassis_fault) {return 3;}
      if (!value.healthy) {return 2;}
      return 1;
    };
  if (!event || priority(feedback) >= priority(*event)) {
    event = feedback;
  }
}

void Driver::receive(Clock::time_point time, const rclcpp::Time & stamp)
{
  std::array<uint8_t, 1024> bytes;
  const auto count = read(fd_, bytes.data(), bytes.size());
  if (count <= 0) {
    if (count < 0 && errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR) {
      disconnect();
    }
    return;
  }
  const auto before = state_at_;
  size_t states = 0;
  bool gap = false, changed = false;
  for (const auto & frame : parser_.read(std::span(bytes).first(count), time, parse_rejects_)) {
    if (frame.type == heartbeat_type) {
      const auto previous = generation_;
      handle_heartbeat(frame, time);
      if (previous && previous != generation_) {
        parser_ = {};
        tcflush(fd_, TCIFLUSH);
        return;
      }
      continue;
    }
    const auto previous = state_;
    const auto sequence = state_sequence_;
    if (!handle_state(frame, time)) {
      continue;
    }
    ++state_frames_;
    ++states;
    state_stamp_ = stamp;
    gap |= sequence && static_cast<uint16_t>(frame.sequence - *sequence) != 1;
    changed |= states > 1 && !same_drive_safety(previous, state_);
    const auto sample = safety(time, stamp);
    if (sample.emergency_stop || sample.chassis_fault) {
      remember(interruption_, sample);
    }
  }

  // One USB read has one host timestamp. Never invent intra-burst sample times.
  const bool saturated = count == static_cast<ssize_t>(bytes.size());
  saturated_reads_ += saturated;
  bool reject = saturated;
  if (states > 1) {
    discontinuity_ = true;
    const bool late = before == Clock::time_point{} || time - before > short_batch_limit;
    long_batches_ += late;
    large_batches_ += states > 4;
    gap_batches_ += gap;
    changed_batches_ += changed;
    reject |= late || states > 4 || gap || changed;
    rejected_batches_ += reject;
    retained_batches_ += !reject;
  }
  if (reject) {
    reset_samples();
    parser_ = {};
    tcflush(fd_, TCIFLUSH);
  }
}

void Driver::serial_loop(std::stop_token stop)
{
  auto last = Clock::now();
  while (!stop.stop_requested() && rclcpp::ok()) {
    // A negative fd is ignored by poll, including during the reconnect backoff.
    pollfd port{fd_, POLLIN, 0};
    const int result = ::poll(&port, 1, 5);
    if (stop.stop_requested() || !rclcpp::ok()) {
      return;
    }
    const auto time = Clock::now();
    max_io_interval_us_ = std::max<int64_t>(max_io_interval_us_,
      std::chrono::duration_cast<std::chrono::microseconds>(time - last).count());
    last = time;
    if ((result < 0 && errno != EINTR) || (port.revents & (POLLERR | POLLHUP | POLLNVAL))) {
      disconnect();
    }
    serial_step(result > 0 && (port.revents & POLLIN));
  }
}

void Driver::serial_step(bool readable)
{
  {
    std::lock_guard lock(exchange_mutex_);
    if (inbox_.status) {
      status_ = std::move(inbox_.status);
    }
    if (inbox_.command) {
      command_ = std::move(inbox_.command);
    }
  }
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
  const auto previous = state_at_;
  if (fd_ >= 0 && state_sequence_ && time - state_at_ >= state_timeout) {
    ++state_timeouts_;
    reset_samples();
    parser_ = {};
    tcflush(fd_, TCIFLUSH);
  } else if (fd_ >= 0 && readable) {
    receive(time, stamp);
  }
  auto feedback = safety(time, stamp);
  const bool fresh_sample = feedback.state_fresh && state_at_ != previous;
  if (sequence_journal_ && generation_ && (*generation_ >> 32) == model_) {
    if (fresh_sample) {
      sequence_journal_->observe(*generation_, state_at_,
        bit(state_.fault_valid, 4) && !bit(state_.fault_state, 4));
    }
    feedback.healthy = sequence_journal_->prepare(*generation_, false) && feedback.healthy;
  }
  if (fresh_sample) {
    ++accepted_states_;
    if (previous != Clock::time_point{} && time > previous) {
      const auto interval = std::chrono::duration_cast<std::chrono::microseconds>(
        time - previous).count();
      max_state_interval_us_ = std::max(max_state_interval_us_, interval);
    }
  }
  if (fd_ >= 0) {
    update_command(feedback, stamp);
    if (fd_ < 0) {
      feedback = safety(time, stamp);
    }
  }
  if (!feedback.healthy || !feedback.automatic_mode || feedback.emergency_stop) {
    remember(interruption_, feedback);
  }
  std::optional<diagnostic_msgs::msg::DiagnosticArray> diagnostic;
  if (time >= diagnostics_at_) {
    diagnostics_at_ = time + 1s;
    diagnostic = diagnostics(feedback);
  }
  std::lock_guard lock(exchange_mutex_);
  output_.feedback = feedback;
  output_.received = state_at_;
  if (diagnostic) {
    output_.diagnostic = std::move(diagnostic);
  }
  if (interruption_) {
    remember(output_.interruption, *interruption_);
  }
  interruption_.reset();
  if (!feedback.state_fresh) {
    output_.head = output_.count = 0;
    output_.overflowing = false;
    discontinuity_ = true;
  } else if (fresh_sample && model_ != 0 && (*generation_ >> 32) == model_) {
    auto & q = output_;
    if (q.count) {
      const auto age = time - q.samples[q.head].received;
      max_backlog_us_ = std::max<int64_t>(max_backlog_us_,
        std::chrono::duration_cast<std::chrono::microseconds>(age).count());
    }
    if (q.count == q.samples.size()) {
      // Drop only the oldest sample. The next one has no continuous predecessor.
      if (!q.overflowing) {
        ++queue_overflows_;
        q.overflowing = true;
      }
      ++dropped_samples_;
      last_overflow_ms_ = std::chrono::duration_cast<std::chrono::milliseconds>(
        time - started_at_).count();
      q.head = (q.head + 1) % q.samples.size();
      q.samples[q.head].continuous = false;
      --q.count;
    }
    const size_t next = (q.head + q.count) % q.samples.size();
    q.samples[next] = {state_, state_at_, state_stamp_, !discontinuity_};
    ++q.count;
    queue_peak_ = std::max<uint64_t>(queue_peak_, q.count);
    discontinuity_ = false;
  }
}

void Driver::run()
{
  Output out;
  {
    std::lock_guard lock(exchange_mutex_);
    out.feedback = output_.feedback;
    out.received = output_.received;
    out.interruption = std::exchange(output_.interruption, std::nullopt);
    out.count = std::exchange(output_.count, 0);
    for (size_t i = 0; i < out.count; ++i) {
      out.samples[i] = output_.samples[(output_.head + i) % output_.samples.size()];
    }
    output_.head = 0;
    output_.overflowing = false;
    out.diagnostic = std::exchange(output_.diagnostic, std::nullopt);
  }
  const auto time = Clock::now();
  if (out.interruption && *out.interruption != out.feedback) {
    safety_pub_->publish(*out.interruption);
  }
  if (!out.feedback.board_feedback ||
    (out.feedback.state_fresh && time - out.received >= state_timeout))
  {
    // The producer may itself be delayed. Never refresh old evidence by republishing it.
    out.feedback = Safety{};
    out.feedback.board_feedback = true;
    out.feedback.body_estop_config_known = physical_config_ >= 0;
    out.feedback.body_estop_configured = physical_config_ == 1;
    out.feedback.stamp = now();
    out.count = 0;
    odometry_at_.reset();
  }
  // Compare both clocks: a new serial frame may share a paused ROS timestamp.
  // Never coalesce an interruption, an abnormal report or its first recovery.
  const bool normal = out.feedback.healthy && out.feedback.automatic_mode &&
    !out.feedback.emergency_stop && !out.interruption;
  if (!normal || !last_normal_ || last_received_ != out.received || *last_normal_ != out.feedback) {
    safety_pub_->publish(out.feedback);
    if (normal) {
      last_normal_ = out.feedback;
      last_received_ = out.received;
    } else {
      last_normal_.reset();
    }
  }
  // Integrate continuous serial samples using their original receive times.
  // If the executor fell behind, catch up locally and publish just the latest
  // fresh pose. Never re-stamp history or feed it back into the safety path.
  bool catching_up = false;
  for (size_t i = 0; i < out.count; ++i) {
    const bool timely = Clock::now() - out.samples[i].received < state_timeout;
    catching_up |= !timely;
    const bool publish = timely && (!catching_up || i + 1 == out.count);
    if (!publish) {
      history_only_.fetch_add(1, std::memory_order_relaxed);
    }
    process_motion(out.samples[i], publish);
  }
  if (out.diagnostic) {
    diagnostic_pub_->publish(*out.diagnostic);
  }
}
}

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<track_sdk::Driver>());
  rclcpp::shutdown();
}
