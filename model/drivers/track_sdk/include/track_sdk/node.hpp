#pragma once

#include <array>
#include <atomic>
#include <mutex>
#include <optional>
#include <thread>
#include <unordered_set>

#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "odom_all_model/differential_drive.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "tf2_ros/transform_broadcaster.h"
#include "track_sdk/protocol.hpp"
#include "zkxs_velocity_arbiter/msg/arbiter_status.hpp"
#include "zkxs_velocity_arbiter/msg/drive_safety.hpp"

namespace track_sdk
{
class SequenceJournal;
class Driver final : public rclcpp::Node
{
public:
  Driver();
  ~Driver() override;

private:
  using Safety = zkxs_velocity_arbiter::msg::DriveSafety;
  using Status = zkxs_velocity_arbiter::msg::ArbiterStatus;
  using Twist = geometry_msgs::msg::TwistStamped;

  struct Sample
  {
    State state;
    Clock::time_point received;
    builtin_interfaces::msg::Time stamp{};
    bool continuous{};
  };
  struct Inbox
  {
    Status::ConstSharedPtr status;
    Twist::ConstSharedPtr command;
  };
  struct Output
  {
    Safety feedback;
    Clock::time_point received{};
    std::optional<Safety> interruption;
    // Keep about 640 ms at 100 Hz. Never use this history for command authorization.
    std::array<Sample, 64> samples{};
    size_t head{};
    bool overflowing{};
    size_t count{};
    std::optional<diagnostic_msgs::msg::DiagnosticArray> diagnostic;
  };

  void run();
  void serial_loop(std::stop_token stop);
  void serial_step(bool readable);
  void receive(Clock::time_point time, const rclcpp::Time & stamp);
  static void remember(std::optional<Safety> & event, const Safety & feedback);
  void open_serial(Clock::time_point time);
  void disconnect();
  void reset_samples();
  void handle_heartbeat(const Frame & frame, Clock::time_point time);
  bool handle_state(const Frame & frame, Clock::time_point time);
  void process_motion(const Sample & sample, bool publish);
  Safety safety(Clock::time_point time, const rclcpp::Time & stamp) const;
  diagnostic_msgs::msg::DiagnosticArray diagnostics(const Safety & feedback);
  void update_command(const Safety & feedback, const rclcpp::Time & stamp);
  bool send(float forward, float yaw);

  std::string device_, odom_frame_, base_frame_, imu_frame_;
  int baud_, physical_config_;
  uint32_t model_;
  double acceleration_scale_, angular_scale_, standstill_limit_, max_pivot_yaw_rad_s_;
  double nav_forward_limit_, nav_reverse_limit_, nav_moving_yaw_limit_;
  double nav_track_speed_limit_, half_track_;
  float odom_wheel_deadband_rad_s_{};
  // Solely owned by the serial worker after construction.
  int fd_{-1};
  Parser parser_;
  ParseRejects parse_rejects_;
  uint64_t accepted_states_{}, missing_sequences_{}, rejected_sequence_{}, rejected_no_heartbeat_{};
  uint64_t retained_batches_{}, rejected_batches_{}, saturated_reads_{};
  uint64_t state_timeouts_{}, heartbeat_timeouts_{}, serial_disconnects_{};
  int64_t max_state_interval_us_{};
  Clock::time_point retry_at_{}, heartbeat_at_{}, state_at_{}, diagnostics_at_{};
  bool discontinuity_{true};
  uint64_t state_frames_{}, long_batches_{}, large_batches_{}, gap_batches_{}, changed_batches_{};
  uint64_t queue_overflows_{}, commands_sent_{};
  uint64_t dropped_samples_{}, queue_peak_{};
  int64_t last_overflow_ms_{}, max_backlog_us_{};
  const Clock::time_point started_at_{Clock::now()};
  std::atomic<uint64_t> history_only_{};
  int64_t max_io_interval_us_{};
  std::optional<Safety> interruption_;
  std::optional<uint64_t> generation_;
  std::unordered_set<uint64_t> retired_;
  std::optional<uint16_t> heartbeat_sequence_, state_sequence_;
  uint16_t command_sequence_{};
  std::unique_ptr<SequenceJournal> sequence_journal_;
  State state_;
  builtin_interfaces::msg::Time state_stamp_;
  bool transmitting_{}, was_permitted_{};
  uint64_t epoch_floor_{};
  int64_t permit_stamp_{}, sent_stamp_{}, last_poll_stamp_{};

  std::optional<odom_all_model::DifferentialDrive> drive_;

  Status::ConstSharedPtr status_;
  Twist::ConstSharedPtr command_;
  // No ROS publication, file access or serial I/O under this mutex.
  std::mutex exchange_mutex_;
  Inbox inbox_;
  Output output_;
  std::optional<Safety> last_normal_;
  Clock::time_point last_received_{};

  // ROS executor only.
  std::optional<Clock::time_point> odometry_at_;
  odom_all_model::Pose2D pose_;
  rclcpp::Subscription<Status>::SharedPtr status_sub_;
  rclcpp::Subscription<Twist>::SharedPtr command_sub_;
  rclcpp::Publisher<Safety>::SharedPtr safety_pub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odometry_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diagnostic_pub_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::jthread serial_;
};
}
