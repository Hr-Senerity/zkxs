#pragma once

#include <memory>
#include <optional>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <zkxs_task_executor/msg/map_view.hpp>
#include <zkxs_task_executor/msg/readiness.hpp>

namespace zkxs_task_executor
{
class MapCoordinator
{
public:
  explicit MapCoordinator(rclcpp::Node & node);
  ~MapCoordinator();

  bool busy() const;
  bool knows(const std::string & id) const;
  std::string begin(const msg::MapJob & job);
  msg::Readiness publish();

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
}
