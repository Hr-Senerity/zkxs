#pragma once

#include <chrono>
#include <functional>
#include <future>
#include <map>
#include <optional>
#include <string>
#include <utility>

#include "rclcpp/rclcpp.hpp"
#include "aether_task_executor/msg/program_state.hpp"
#include "aether_task_executor/srv/program_action.hpp"

namespace aether_task_executor
{
enum class ProgramObservation {running, missing_services, partial_exit, stopped};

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
  using Prepare = std::function<std::optional<std::string>(const Action::Request &)>;
  using Observe = std::function<ProgramObservation()>;
  using StateChanged = std::function<void(bool)>;

  ProgramManager(rclcpp::Node & node, std::string vehicle_id, CheckLease check_lease);
  void register_handlers(Handler start, Handler stop);
  void supervise(Prepare prepare, Observe observe, StateChanged changed);
  bool running() const {return !observe_ || state_.state == "RUNNING";}
  bool admits_task() const {return running() && !missing_services_;}
  bool busy() const {return state_.status == "ACCEPTED";}

private:
  using Clock = std::chrono::steady_clock;
  using Key = std::pair<std::string, std::string>;
  struct Receipt
  {
    Action::Request request;
    msg::ProgramState accepted;
    std::optional<msg::ProgramState> terminal;
    Clock::time_point when;
  };

  void command(const Action::Request & request, Action::Response & response);
  void tick();
  void publish();
  void complete(ProgramResult result);

  rclcpp::Node & node_;
  CheckLease check_lease_;
  Handler start_, stop_;
  Prepare prepare_;
  Observe observe_;
  StateChanged changed_;
  msg::ProgramState state_;
  std::map<Key, Receipt> receipts_;
  Key active_;
  Clock::time_point next_observation_{};
  std::future<ProgramResult> result_;
  unsigned missing_services_{};
  bool dispatch_{false};
  rclcpp::Publisher<msg::ProgramState>::SharedPtr status_;
  rclcpp::Service<Action>::SharedPtr service_;
  rclcpp::TimerBase::SharedPtr timer_;
};
}
