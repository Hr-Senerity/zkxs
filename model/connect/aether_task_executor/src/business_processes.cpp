#include "aether_task_executor/business_processes.hpp"

#include <algorithm>
#include <cerrno>
#include <csignal>
#include <regex>
#include <stdexcept>
#include <spawn.h>
#include <sys/wait.h>
#include <thread>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <lifecycle_msgs/srv/get_state.hpp>
#include <mola_msgs/srv/mola_runtime_param_get.hpp>
#include <mola_msgs/srv/mola_runtime_param_set.hpp>
#include <nav2_msgs/srv/manage_lifecycle_nodes.hpp>
#include <std_srvs/srv/trigger.hpp>

extern char ** environ;

namespace aether_task_executor
{
namespace
{
using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;

std::string vehicle_share(rclcpp::Node & node)
{
  const auto package = node.declare_parameter("program_vehicle_package", std::string{});
  if (!std::regex_match(package, std::regex("[a-z][a-z0-9_]*"))) {
    throw std::invalid_argument("Business control requires a resolved program_vehicle_package");
  }
  return ament_index_cpp::get_package_share_directory(package);
}
}

BusinessProcesses::BusinessProcesses(rclcpp::Node & node)
: node_(node),
  share_(vehicle_share(node)),
  nav_map_topic_(node.declare_parameter("program_navigation_map_topic", std::string("/map"))),
  nav_map_file_(node.declare_parameter("program_navigation_map_file", std::string())),
  navigation_active_(node.create_client<std_srvs::srv::Trigger>(
    "/lifecycle_manager_navigation/is_active")),
  processes_{{
    {"mola.launch.py", {
        node.create_client<mola_msgs::srv::MolaRuntimeParamGet>("/mola_runtime_param_get"),
        node.create_client<mola_msgs::srv::MolaRuntimeParamSet>("/mola_runtime_param_set")}},
    {"mola_grid.launch.py", {
        node.create_client<std_srvs::srv::Trigger>("/aether_mola_grid/new_map"),
        node.create_client<std_srvs::srv::Trigger>("/aether_mola_grid/pause_map")}},
    {"navigation.launch.py", {
        node.create_client<lifecycle_msgs::srv::GetState>("/controller_server/get_state"),
        node.create_client<lifecycle_msgs::srv::GetState>("/planner_server/get_state"),
        node.create_client<lifecycle_msgs::srv::GetState>("/behavior_server/get_state"),
        node.create_client<lifecycle_msgs::srv::GetState>("/bt_navigator/get_state"),
        node.create_client<nav2_msgs::srv::ManageLifecycleNodes>(
          "/lifecycle_manager_navigation/manage_nodes"), navigation_active_}}
  }}
{
  if (!nav_map_file_.empty()) {
    processes_.back().services.push_back(
      node.create_client<lifecycle_msgs::srv::GetState>("/map_server/get_state"));
  }
}

BusinessProcesses::~BusinessProcesses()
{
  for (auto it = processes_.rbegin(); it != processes_.rend(); ++it) {
    if (!exit(*it)) {
      RCLCPP_ERROR(node_.get_logger(), "Exit not confirmed for %s during shutdown", it->launch);
    }
  }
}

bool BusinessProcesses::spawn(Process & process)
{
  std::vector<std::string> args{"ros2", "launch",
    share_ + "/robot_core/launch/function/" + process.launch};
  if (&process == &processes_.back()) {
    args.push_back("map_topic:=" + nav_map_topic_);
    args.push_back("required_nodes:=true");
    if (!nav_map_file_.empty()) {
      args.push_back("map_file:=" + nav_map_file_);
    }
  }
  std::vector<char *> argv;
  for (auto & item : args) {
    argv.push_back(item.data());
  }
  argv.push_back(nullptr);
  posix_spawnattr_t attrs;
  if (posix_spawnattr_init(&attrs) != 0) {
    return false;
  }
  sigset_t unblocked;
  sigemptyset(&unblocked);
  int error = posix_spawnattr_setpgroup(&attrs, 0);
  if (error == 0) {
    error = posix_spawnattr_setsigmask(&attrs, &unblocked);
  }
  if (error == 0) {
    error = posix_spawnattr_setflags(&attrs, POSIX_SPAWN_SETPGROUP | POSIX_SPAWN_SETSIGMASK);
  }
  pid_t pid;
  if (error == 0) {
    error = posix_spawnp(&pid, argv.front(), nullptr, &attrs, argv.data(), environ);
  }
  posix_spawnattr_destroy(&attrs);
  if (error != 0) {
    RCLCPP_ERROR(node_.get_logger(), "Cannot launch %s (errno %d)", process.launch, error);
    return false;
  }
  process.group = pid;
  process.reaped = false;
  return true;
}

bool BusinessProcesses::reap(Process & process)
{
  if (process.group == 0) {
    return false;
  }
  if (!process.reaped) {
    const auto result = waitpid(process.group, nullptr, WNOHANG);
    process.reaped = result == process.group || (result < 0 && errno == ECHILD);
  }
  if (process.reaped && kill(-process.group, 0) < 0 && errno == ESRCH) {
    process.group = 0;
  }
  return process.group != 0 && !process.reaped;
}

bool BusinessProcesses::services_ready(const Process & process) const
{
  return std::ranges::all_of(process.services, [](const auto & client) {
    return client->service_is_ready();
  });
}

bool BusinessProcesses::wait_for_navigation_active(Process & process)
{
  const auto deadline = Clock::now() + 30s;
  while (rclcpp::ok() && reap(process) && Clock::now() < deadline) {
    if (navigation_active_->service_is_ready()) {
      auto request = navigation_active_->async_send_request(
        std::make_shared<std_srvs::srv::Trigger::Request>());
      if (request.wait_for(250ms) == std::future_status::ready) {
        if (request.get()->success) {
          return true;
        }
      } else {
        navigation_active_->remove_pending_request(request.request_id);
      }
    }
    std::this_thread::sleep_for(100ms);
  }
  return false;
}

bool BusinessProcesses::exit(Process & process)
{
  reap(process);
  if (process.group == 0) {
    return true;
  }
  // Ask the launch leader to stop its children first. If that fails, signal its owned group.
  if (!process.reaped) {
    kill(process.group, SIGINT);
  }
  const auto wait_for_exit = [&process, this](std::chrono::seconds timeout) {
    const auto deadline = Clock::now() + timeout;
    do {
      reap(process);
      if (process.group == 0) {
        return true;
      }
      std::this_thread::sleep_for(100ms);
    } while (Clock::now() < deadline);
    return false;
  };
  if (wait_for_exit(5s)) {
    return true;
  }
  kill(-process.group, SIGTERM);
  if (wait_for_exit(3s)) {
    return true;
  }
  RCLCPP_WARN(node_.get_logger(), "Forcing the remaining managed processes for %s to exit", process.launch);
  kill(-process.group, SIGKILL);
  return wait_for_exit(2s);
}

ProgramResult BusinessProcesses::start_failure()
{
  const auto cleanup = stop();
  return {cleanup.confirmed_state,
    cleanup.error_code.empty() ? "PROGRAM_START_FAILED" : "PROGRAM_EXIT_UNCONFIRMED"};
}

ProgramResult BusinessProcesses::start()
{
  // After forced shutdown, peers may keep the old DDS endpoints until the lease expires.
  const auto discovery_deadline = Clock::now() + 25s;
  while (true) {
    const bool conflict = std::ranges::any_of(processes_, [](const auto & process) {
      return process.group != 0 || std::ranges::any_of(process.services, [](const auto & client) {
        return client->service_is_ready();
      });
    });
    if (!conflict) {
      break;
    }
    if (!rclcpp::ok() || Clock::now() >= discovery_deadline) {
      RCLCPP_ERROR(node_.get_logger(), "Managed business ROS services are already present");
      return {{}, "PROGRAM_PROCESS_CONFLICT"};
    }
    std::this_thread::sleep_for(100ms);
  }
  for (auto & process : processes_) {
    if (!rclcpp::ok() || !spawn(process)) {
      return start_failure();
    }
    const auto deadline = Clock::now() + 20s;
    while (rclcpp::ok() && reap(process) && !services_ready(process) && Clock::now() < deadline) {
      std::this_thread::sleep_for(100ms);
    }
    if (!rclcpp::ok() || !reap(process) || !services_ready(process)) {
      RCLCPP_ERROR(node_.get_logger(), "Required services unavailable for %s", process.launch);
      return start_failure();
    }
  }
  // Nav2 advertises its services before configuration and activation finish.
  if (!wait_for_navigation_active(processes_.back())) {
    RCLCPP_ERROR(node_.get_logger(), "Nav2 lifecycle activation was not confirmed");
    return start_failure();
  }
  return observe() == ProgramObservation::running ? ProgramResult{"RUNNING", {}} : start_failure();
}

ProgramResult BusinessProcesses::stop()
{
  for (auto it = processes_.rbegin(); it != processes_.rend(); ++it) {
    if (!exit(*it)) {
      RCLCPP_ERROR(node_.get_logger(), "Exit not confirmed for %s", it->launch);
      return {{}, "PROGRAM_EXIT_UNCONFIRMED"};
    }
  }
  return {"STOPPED", {}};
}

ProgramObservation BusinessProcesses::observe()
{
  bool alive = true;
  bool any = false;
  for (auto & process : processes_) {
    if (!reap(process)) {alive = false;}
    any = any || process.group != 0;
  }
  if (!alive) {
    return any ? ProgramObservation::partial_exit : ProgramObservation::stopped;
  }
  for (const auto & process : processes_) {
    if (!services_ready(process)) {return ProgramObservation::missing_services;}
  }
  return ProgramObservation::running;
}
}
