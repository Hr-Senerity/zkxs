#pragma once

#include <memory>
#include <optional>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <aether_velocity_arbiter/msg/arbiter_status.hpp>
#include <aether_velocity_arbiter/msg/drive_safety.hpp>
#include <aether_task_executor/msg/map_view.hpp>
#include <aether_task_executor/msg/readiness.hpp>

namespace aether_task_executor
{
class MapCoordinator
{
public:
  explicit MapCoordinator(rclcpp::Node & node);
  ~MapCoordinator();

  void observe_drive(aether_velocity_arbiter::msg::DriveSafety::ConstSharedPtr value);
  void observe_arbiter(aether_velocity_arbiter::msg::ArbiterStatus::ConstSharedPtr value);
  bool busy() const;
  bool knows(const std::string & id) const;
  std::string begin(const msg::MapJob & job);
  std::string confirm_program_stop(const std::string & disposition) const;
  void set_business_available(bool available);
  msg::Readiness publish();

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
}
