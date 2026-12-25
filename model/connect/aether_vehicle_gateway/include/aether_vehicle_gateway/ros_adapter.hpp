#pragma once

#include <std_msgs/msg/u_int8.hpp>
#include <chrono>
#include <deque>
#include <string>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <mutex>
#include <optional>

#include <std_msgs/msg/float32.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <rclcpp/rclcpp.hpp>
#include <aether_task_executor/msg/control_lease.hpp>
#include <aether_task_executor/msg/readiness.hpp>
#include <aether_task_executor/msg/task_view.hpp>
#include <aether_task_executor/msg/navigation_activity.hpp>
#include <aether_task_executor/msg/vision_view.hpp>
#include <aether_task_executor/srv/get_task.hpp>
#include <aether_task_executor/srv/fleet_follow.hpp>
#include <aether_task_executor/srv/mutate_task.hpp>
#include <aether_task_executor/srv/program_action.hpp>
#include <aether_task_executor/srv/teleop.hpp>
#include <aether_task_executor/srv/set_vision.hpp>
#include <aether_velocity_arbiter/msg/arbiter_status.hpp>
#include <aether_velocity_arbiter/msg/drive_safety.hpp>
#include <aether_velocity_arbiter/srv/reset_estop.hpp>
#include <aether_velocity_arbiter/srv/set_soft_estop.hpp>
#include "aether_vehicle_gateway/battery.hpp"

namespace aether_vehicle_gateway
{
class RosAdapter : public rclcpp::Node
{
public:
  using Ready = aether_task_executor::msg::Readiness;
  using Binding = aether_task_executor::msg::MapBinding;
  using Task = aether_task_executor::msg::TaskStatus;
  using TaskView = aether_task_executor::msg::TaskView;
  using NavigationActivity = aether_task_executor::msg::NavigationActivity;
  using Lease = aether_task_executor::msg::ControlLease;
  using Mutate = aether_task_executor::srv::MutateTask;
  using ProgramAction = aether_task_executor::srv::ProgramAction;
  using Program = aether_task_executor::msg::ProgramState;
  using Get = aether_task_executor::srv::GetTask;
  using Arbiter = aether_velocity_arbiter::msg::ArbiterStatus;
  using Drive = aether_velocity_arbiter::msg::DriveSafety;
  using Reset = aether_velocity_arbiter::srv::ResetEstop;
  using SoftEstop = aether_velocity_arbiter::srv::SetSoftEstop;
  using Teleop = aether_task_executor::srv::Teleop;
  using VisionView = aether_task_executor::msg::VisionView;
  using SetVision = aether_task_executor::srv::SetVision;
  using FleetFollow = aether_task_executor::srv::FleetFollow;
  using Odom = nav_msgs::msg::Odometry;

  struct State
  {
    std::string lidar{"UNKNOWN"};
    std::string lidar_detail;
    std::optional<double> battery_pct;
    std::optional<Ready> ready;
    std::optional<Arbiter> arbiter;
    std::optional<Drive> drive;
    std::chrono::steady_clock::time_point drive_received{};
    std::optional<Odom> odom;
    std::optional<Odom> pose;
    std::optional<float> match_quality;
    std::chrono::steady_clock::time_point quality_received{};
    std::optional<TaskView> task;
    std::optional<Program> program;
    std::optional<NavigationActivity> navigation_activity;
    std::optional<VisionView> vision;
    std::deque<TaskView> updates;
    std::int64_t binding_since_ns{};
    bool events_lost{};
  };

  RosAdapter();
  State sample(bool drain_updates = false);
  std::optional<std::int64_t> age_ms(const builtin_interfaces::msg::Time & stamp);
  void publish_lease(Lease lease);
  std::shared_ptr<Mutate::Response> mutate(const Mutate::Request & request);
  std::shared_ptr<Get::Response> get(const std::string & vehicle_id, const std::string & task_id);
  bool mutate_ready() const;
  bool program_ready() const;
  std::shared_ptr<ProgramAction::Response> program_action(const ProgramAction::Request & request);
  std::shared_ptr<Reset::Response> reset_estop(std::uint64_t generation, bool clear_app_soft, const std::string & continue_id);
  bool reset_ready() const;
  std::shared_ptr<SoftEstop::Response> set_soft_estop(std::uint64_t generation, bool active, int64_t until_ns);
  bool soft_estop_ready() const;
  std::shared_ptr<Teleop::Response> teleop(Teleop::Request request);
  bool teleop_ready() const;
  void publish_control_mode(uint8_t value);
  bool vision_ready() const;
  std::shared_ptr<SetVision::Response> set_vision(SetVision::Request request);
  bool follow_path_enabled() const;
  bool fleet_follow_ready() const;
  std::shared_ptr<FleetFollow::Response> fleet_follow(const FleetFollow::Request & request);

private:
  std::mutex mutex_;
  State state_;
  BatteryReading battery_;
  std::chrono::steady_clock::time_point lidar_received_{};
  rclcpp::Subscription<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diagnostics_;
  rclcpp::Subscription<Ready>::SharedPtr readiness_;
  rclcpp::Subscription<Arbiter>::SharedPtr arbiter_;
  rclcpp::Subscription<Drive>::SharedPtr drive_;
  rclcpp::Subscription<Odom>::SharedPtr odom_, pose_;
  rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr quality_;
  std::int64_t quality_since_ns_{};
  rclcpp::Subscription<TaskView>::SharedPtr task_;
  rclcpp::Subscription<Program>::SharedPtr program_;
  rclcpp::Subscription<NavigationActivity>::SharedPtr navigation_activity_;
  rclcpp::Subscription<VisionView>::SharedPtr vision_view_;
  rclcpp::Publisher<Lease>::SharedPtr leases_;
  rclcpp::Client<Mutate>::SharedPtr mutate_;
  rclcpp::Client<ProgramAction>::SharedPtr program_action_;
  rclcpp::Client<Get>::SharedPtr get_;
  rclcpp::Client<Reset>::SharedPtr reset_;
  rclcpp::Client<SoftEstop>::SharedPtr soft_estop_;
  rclcpp::Publisher<std_msgs::msg::UInt8>::SharedPtr control_mode_;
  rclcpp::Client<Teleop>::SharedPtr teleop_;
  rclcpp::Client<SetVision>::SharedPtr set_vision_;
  rclcpp::Client<FleetFollow>::SharedPtr fleet_follow_;
  bool follow_path_enabled_{};
};
}
