#pragma once

#include <chrono>
#include <functional>
#include <future>
#include <map>
#include <string>
#include <utility>

#include "rclcpp/rclcpp.hpp"
#include "zkxs_task_executor/msg/program_state.hpp"
#include "zkxs_task_executor/srv/program_action.hpp"

namespace zkxs_task_executor
{
struct ProgramResult
{
  std::string confirmed_state;
  std::string error_code;
};

class ProgramManager
{
public:
  using Action = srv::ProgramAction;
  using Handler = std::function<ProgramResult()>;
  using CheckLease = std::function<bool(const Action::Request &)>;

  ProgramManager(rclcpp::Node & node, std::string vehicle_id, CheckLease check_lease);
  void register_handlers(Handler start, Handler stop);

private:
  using Clock = std::chrono::steady_clock;
  struct Receipt
  {
    Action::Request request;
    msg::ProgramState accepted;
    Clock::time_point when;
  };

  void command(const Action::Request & request, Action::Response & response);
  void tick();
  void publish();

  rclcpp::Node & node_;
  CheckLease check_lease_;
  Handler start_, stop_;
  msg::ProgramState state_;
  std::map<std::pair<std::string, std::string>, Receipt> receipts_;
  std::future<ProgramResult> result_;
  bool dispatch_{false};
  rclcpp::Publisher<msg::ProgramState>::SharedPtr status_;
  rclcpp::Service<Action>::SharedPtr service_;
  rclcpp::TimerBase::SharedPtr timer_;
};
}
