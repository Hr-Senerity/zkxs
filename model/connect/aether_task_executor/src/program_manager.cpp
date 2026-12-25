#include "aether_task_executor/program_manager.hpp"

#include <algorithm>
#include <cstdlib>
#include <stdexcept>
#include <string_view>

namespace aether_task_executor
{
namespace
{
using namespace std::chrono_literals;

bool same_command(const srv::ProgramAction::Request & a, const srv::ProgramAction::Request & b)
{
  return a.action == b.action && a.mapping_disposition == b.mapping_disposition &&
         a.expected_revision == b.expected_revision &&
         a.lease_id == b.lease_id && a.lease_epoch == b.lease_epoch;
}
}

ProgramManager::ProgramManager(rclcpp::Node & node, std::string vehicle_id, CheckLease check_lease)
: node_(node), check_lease_(std::move(check_lease))
{
  state_.vehicle_id = std::move(vehicle_id);
  state_.revision = std::chrono::duration_cast<std::chrono::nanoseconds>(
    Clock::now().time_since_epoch()).count();
  state_.state = "UNKNOWN";
  const auto simulation = node_.declare_parameter("isolated_program_backend", std::string("disabled"));
  const auto domain = std::getenv("ROS_DOMAIN_ID");
  const auto discovery = std::getenv("ROS_AUTOMATIC_DISCOVERY_RANGE");
  if ((simulation == "success" || simulation == "failure") &&
    state_.vehicle_id.starts_with("aether-program-test-") && domain &&
    (std::string_view(domain) == "206" || std::string_view(domain) == "207") &&
    discovery && std::string_view(discovery) == "LOCALHOST")
  {
    if (simulation == "success") {
      register_handlers([] {return ProgramResult{"RUNNING", {}};},
        [] {return ProgramResult{"STOPPED", {}};});
    } else {
      register_handlers([] {return ProgramResult{{}, "PROGRAM_START_FAILED"};},
        [] {return ProgramResult{{}, "PROGRAM_STOP_FAILED"};});
    }
  } else if (simulation != "disabled") {
    throw std::invalid_argument("Program simulation requires its dedicated test identity and local ROS domain");
  }
  status_ = node_.create_publisher<msg::ProgramState>(
    "~/program_state", rclcpp::QoS(1).reliable().transient_local());
  service_ = node_.create_service<Action>("~/program_action",
    [this](Action::Request::SharedPtr req, Action::Response::SharedPtr reply) {
      command(*req, *reply);
    });
  timer_ = node_.create_wall_timer(100ms, [this] {tick();});
  publish();
}

void ProgramManager::register_handlers(Handler start, Handler stop)
{
  start_ = std::move(start);
  stop_ = std::move(stop);
}

void ProgramManager::supervise(Prepare prepare, Observe observe, StateChanged changed)
{
  prepare_ = std::move(prepare);
  observe_ = std::move(observe);
  changed_ = std::move(changed);
  state_.state = "STOPPED";
  ++state_.revision;
  changed_(false);
  publish();
}

void ProgramManager::command(const Action::Request & request, Action::Response & response)
{
  if (request.vehicle_id != state_.vehicle_id || request.principal.empty() ||
    request.request_id.size() != 36)
  {
    response.error_code = "INVALID_ARGUMENT";
    return;
  }
  const auto now = Clock::now();
  std::erase_if(receipts_, [now](const auto & entry) {return now - entry.second.when >= 24h;});
  const Key key{request.principal, request.request_id};
  if (request.query_only) {
    if (const auto prior = receipts_.find(key); prior != receipts_.end()) {
      response.accepted = true;
      response.program = prior->second.terminal.value_or(prior->second.accepted);
    } else {
      response.error_code = "NOT_FOUND";
    }
    return;
  }
  if ((request.action != "start" && request.action != "stop" && request.action != "restart") ||
    (!request.mapping_disposition.empty() && request.mapping_disposition != "saved" &&
    request.mapping_disposition != "discard"))
  {
    response.error_code = "INVALID_ARGUMENT";
    return;
  }
  if (const auto prior = receipts_.find(key); prior != receipts_.end()) {
    if (same_command(prior->second.request, request)) {
      response.accepted = true;
      response.program = prior->second.accepted;
    } else {
      response.error_code = "ID_CONFLICT";
    }
    return;
  }
  if (request.lookup_only) {
    response.error_code = "PROGRAM_UNCONFIRMED";
  } else if (!check_lease_(request)) {
    response.error_code = "LEASE_EXPIRED";
  } else if (request.expected_revision != state_.revision) {
    response.error_code = "STALE_REVISION";
  } else if (state_.status == "ACCEPTED") {
    response.error_code = "PROGRAM_BUSY";
  } else if (observe_ &&
    ((request.action == "start" && state_.state != "STOPPED") ||
    (request.action != "start" && state_.state == "STOPPED")))
  {
    response.error_code = "PROGRAM_STATE_CONFLICT";
  } else if (receipts_.size() >= 4096) {
    response.error_code = "QUOTA_EXCEEDED";
  } else {
    ++state_.revision;
    state_.request_id = request.request_id;
    state_.action = request.action;
    state_.status = "ACCEPTED";
    state_.error_code.clear();
    publish();
    receipts_.emplace(key, Receipt{request, state_, {}, now});
    active_ = key;
    response.accepted = true;
    response.program = state_;
    dispatch_ = true;
  }
}

void ProgramManager::tick()
{
  if (dispatch_) {
    const auto & request = receipts_.at(active_).request;
    const bool start = request.action == "start";
    const bool restart = request.action == "restart";
    if ((!start && !stop_) || ((start || restart) && !start_)) {
      complete({state_.state, "PROGRAM_NOT_CONFIGURED"});
      state_.status = "NOT_CONFIGURED";
      receipts_.at(active_).terminal = state_;
    } else {
      try {
        if (prepare_) {
          const auto ready = prepare_(request);
          if (!ready) {
            publish();
            return;
          }
          if (!ready->empty()) {
            complete({state_.state, *ready});
            publish();
            return;
          }
        }
        dispatch_ = false;
        result_ = std::async(std::launch::async, [this, start, restart] {
          if (start) {
            return start_();
          }
          auto result = stop_();
          if (restart && result.error_code.empty() && result.confirmed_state == "STOPPED") {
            return start_();
          }
          return result;
        });
      } catch (const std::exception &) {
        complete({{}, "PROGRAM_UNCONFIRMED"});
      }
    }
  } else if (result_.valid() && result_.wait_for(0ms) == std::future_status::ready) {
    ProgramResult result;
    try {
      result = result_.get();
    } catch (const std::exception &) {
      result.error_code = "PROGRAM_UNCONFIRMED";
    }
    complete(std::move(result));
  } else if (!result_.valid() && observe_ && Clock::now() >= next_observation_) {
    next_observation_ = Clock::now() + 1s;
    const auto sample = observe_();
    // A discovery gap blocks admission immediately. Only repeated misses invalidate the map.
    if (sample == ProgramObservation::missing_services && running()) {
      ++missing_services_;
      if (missing_services_ < 3) {
        publish();
        return;
      }
    } else {
      missing_services_ = 0;
    }
    std::string observed = sample == ProgramObservation::running ? "RUNNING" :
      sample == ProgramObservation::stopped ? "STOPPED" : "UNKNOWN";
    if (observed != state_.state) {
      ++state_.revision;
      state_.state = std::move(observed);
      changed_(state_.state == "RUNNING");
    }
  }
  publish();
}

void ProgramManager::complete(ProgramResult result)
{
  dispatch_ = false;
  ++state_.revision;
  const auto * target = state_.action == "stop" ? "STOPPED" : "RUNNING";
  if (result.error_code.empty()) {missing_services_ = 0;}
  const bool confirmed = result.error_code.empty() && result.confirmed_state == target;
  state_.state = result.confirmed_state.empty() ? "UNKNOWN" : std::move(result.confirmed_state);
  state_.status = confirmed ? "SUCCEEDED" : "FAILED";
  state_.error_code = confirmed ? "" :
    result.error_code.empty() ? "PROGRAM_UNCONFIRMED" : std::move(result.error_code);
  receipts_.at(active_).terminal = state_;
  if (changed_) {
    changed_(state_.state == "RUNNING");
  }
}

void ProgramManager::publish()
{
  state_.stamp = node_.now();
  status_->publish(state_);
}
}
