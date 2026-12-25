#pragma once

#include <array>
#include <string>
#include <sys/types.h>
#include <vector>

#include <std_srvs/srv/trigger.hpp>

#include "aether_task_executor/program_manager.hpp"

namespace aether_task_executor
{
class BusinessProcesses
{
public:
  explicit BusinessProcesses(rclcpp::Node & node);
  ~BusinessProcesses();
  ProgramResult start();
  ProgramResult stop();
  ProgramObservation observe();
  // Only read on the executor thread when the program manager is idle.
  pid_t navigation_group() const {return processes_.back().group;}

private:
  struct Process
  {
    const char * launch;
    std::vector<rclcpp::ClientBase::SharedPtr> services;
    pid_t group{0};
    bool reaped{false};
  };

  bool spawn(Process & process);
  bool reap(Process & process);
  bool services_ready(const Process & process) const;
  bool wait_for_navigation_active(Process & process);
  bool exit(Process & process);
  ProgramResult start_failure();

  rclcpp::Node & node_;
  std::string share_, nav_map_topic_, nav_map_file_;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr navigation_active_;
  std::array<Process, 3> processes_;
};
}
