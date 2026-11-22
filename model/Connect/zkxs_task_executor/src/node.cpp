#include "zkxs_task_executor/node.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <iomanip>
#include <limits>
#include <numbers>
#include <random>
#include <regex>
#include <sstream>

#include <nlohmann/json.hpp>

namespace zkxs_task_executor
{
namespace
{
int64_t stamp_ns(const builtin_interfaces::msg::Time & time)
{
  if (time.sec < 0 || time.nanosec >= 1000000000) {
    return 0;
  }
  return int64_t{time.sec} * 1000000000 + time.nanosec;
}

bool finished(const msg::TaskStatus & task)
{
  return task.status == msg::TaskStatus::SUCCEEDED || task.status == msg::TaskStatus::FAILED ||
         task.status == msg::TaskStatus::CANCELED;
}

bool valid_binding(const msg::MapBinding & binding)
{
  const auto sized = [](const std::string & id) {return !id.empty() && id.size() <= 64;};
  return binding.coordinate_epoch != 0 &&
         ((binding.kind == msg::MapBinding::SAVED_MAP &&
           sized(binding.map_id) && sized(binding.version) && binding.localization_session_id.empty()) ||
          (binding.kind == msg::MapBinding::LOCALIZATION_SESSION &&
           sized(binding.localization_session_id) && binding.map_id.empty() && binding.version.empty()));
}

std::string new_id()
{
  std::random_device entropy;
  std::ostringstream id;
  id << std::hex << std::setfill('0');
  for (unsigned i = 0; i < 4; ++i) {
    id << std::setw(8) << static_cast<uint32_t>(entropy());
  }
  return id.str();
}

std::string fingerprint(const srv::MutateTask::Request & r)
{
  const auto & b = r.binding;
  return nlohmann::json::array({r.operation, r.vehicle_id, r.expected_revision, r.lease_id,
    r.lease_epoch, r.task_id, b.kind, b.map_id, b.version, b.localization_session_id,
    b.coordinate_epoch, r.x_m, r.y_m, r.yaw_rad}).dump();
}
}

TaskExecutor::TaskExecutor()
: Node("zkxs_task_executor"),
  vehicle_id_(declare_parameter("vehicle_id", std::string("zkxs-001"))),
  journal_(declare_parameter("state_file", std::string("/workspace/zkxs/maps/task_executor/state.cbor"))),
  readiness_timeout_(duration("readiness_timeout_ms", 800, 10000)),
  lease_timeout_(duration("control_lease_timeout_ms", 3000, 10000)),
  drive_timeout_(duration("drive_timeout_ms", 250, 10000)),
  action_timeout_(duration("action_response_timeout_ms", 2000, 60000)),
  stop_timeout_(duration("stop_confirmation_timeout_ms", 3000, 60000)),
  arbiter_timeout_(duration("arbiter_ack_timeout_ms", 1000, 10000)),
  task_timeout_(duration("task_timeout_ms", 1800000, 86400000))
{
  if (vehicle_id_.empty() || vehicle_id_.size() > 64) {
    throw std::invalid_argument("Invalid vehicle_id");
  }
  if (!journal_.latest_id.empty() && task().vehicle_id != vehicle_id_) {
    throw std::runtime_error("Task journal belongs to another vehicle");
  }
  const auto reliable = rclcpp::QoS(1).reliable().durability_volatile();
  nav_ = rclcpp_action::create_client<Nav>(this, "/navigate_to_pose");
  authorization_ = create_publisher<Authorization>("/control/speed_authorization", reliable);
  status_ = create_publisher<Task>("/task_executor/status", rclcpp::QoS(1).reliable().transient_local());
  view_ = create_publisher<msg::TaskView>(
    "/task_executor/view", rclcpp::QoS(64).reliable().transient_local());
  readiness_sub_ = create_subscription<msg::Readiness>(
    "/task_executor/readiness", reliable, [this](msg::Readiness::ConstSharedPtr data) {
      if (readiness_ && data->binding.coordinate_epoch < readiness_->message.binding.coordinate_epoch) {
        return;
      }
      update(readiness_, *data, readiness_timeout_);
    });
  lease_sub_ = create_subscription<msg::ControlLease>(
    "/task_executor/control_lease", reliable, [this](msg::ControlLease::ConstSharedPtr data) {
      if (lease_ && data->revision < lease_->message.revision) {
        return;
      }
      update(lease_, *data, lease_timeout_);
    });
  drive_sub_ = create_subscription<Drive>(
    "/control/drive_safety", rclcpp::QoS(10).reliable().durability_volatile(),
    [this](Drive::ConstSharedPtr data) {
      update(drive_, *data, drive_timeout_);
      if (data->emergency_stop && attempt_ && !attempt_->stop_result) {
        start_stop(Task::WAIT_ESTOP, "ESTOP_ACTIVE");
      }
    });
  arbiter_sub_ = create_subscription<Arbiter>(
    "/control/arbiter_status", reliable, [this](Arbiter::ConstSharedPtr data) {
      update(arbiter_, *data, drive_timeout_);
      if (arbiter_) {
        highest_epoch_ = std::max(highest_epoch_, arbiter_->message.lease_epoch);
      }
    });
  mutate_server_ = create_service<Mutate>(
    "~/mutate", [this](Mutate::Request::SharedPtr req, Mutate::Response::SharedPtr out) {
      mutate(*req, *out);
    });
  get_server_ = create_service<Get>(
    "~/get", [this](Get::Request::SharedPtr req, Get::Response::SharedPtr out) {get(*req, *out);});
  if (!journal_.latest_id.empty() && !finished(task())) {
    recovery_required_ = true;
    // A restarted action client cannot prove the old goal has terminated.
    transition(task().status, "RECOVERY_REQUIRED");
  } else {
    publish();
  }
  timer_ = create_wall_timer(Millis(100), [this] {
      tick();
      publish_view();
    });
}

TaskExecutor::Millis TaskExecutor::duration(const char * name, int64_t fallback, int64_t maximum)
{
  const auto value = declare_parameter(name, fallback);
  if (value < 100 || value > maximum) {
    throw std::invalid_argument(std::string("Invalid duration for ") + name);
  }
  return Millis(value);
}

template<class Message>
bool TaskExecutor::fresh(const std::optional<Input<Message>> & input, Millis limit) const
{
  if (!input || Clock::now() - input->received >= limit) {
    return false;
  }
  const auto stamp = stamp_ns(input->message.stamp);
  const auto age = now().nanoseconds() - stamp;
  return stamp > 0 && age >= -25000000 && age < std::chrono::nanoseconds(limit).count();
}

template<class Message>
void TaskExecutor::update(std::optional<Input<Message>> & slot, const Message & msg, Millis limit)
{
  const auto stamp = stamp_ns(msg.stamp);
  const std::optional<Input<Message>> sample{Input<Message>{msg, Clock::now()}};
  if (fresh(sample, limit) && (!slot || stamp > stamp_ns(slot->message.stamp))) {
    slot = sample;
  }
}

bool TaskExecutor::save()
{
  try {
    journal_.save();
    return true;
  } catch (const std::exception & error) {
    storage_failed_ = true;
    RCLCPP_ERROR(get_logger(), "Task journal failed, motion renewal suspended: %s", error.what());
    return false;
  }
}

TaskExecutor::Task & TaskExecutor::task() {return journal_.tasks.at(journal_.latest_id);}
const TaskExecutor::Task & TaskExecutor::task() const {return journal_.tasks.at(journal_.latest_id);}

void TaskExecutor::publish()
{
  if (!journal_.latest_id.empty()) {
    status_->publish(task());
    publish_view(true);
  }
}

void TaskExecutor::publish_view(bool task_changed)
{
  if (journal_.latest_id.empty()) {
    return;
  }
  const auto reason = resume_error(task());
  const std::string current = reason ? reason : "";
  if (task_changed || current != last_resume_block_) {
    last_resume_block_ = current;
    msg::TaskView view;
    view.task = task();
    view.resume_allowed = !reason;
    view.resume_block_reason = current;
    view_->publish(view);
  }
}

void TaskExecutor::transition(uint8_t status, const char * reason, bool record)
{
  if (task().status == status && task().reason == reason) {
    return;
  }
  task().status = status;
  task().reason = reason;
  task().updated_at = now();
  ++task().revision;
  if (record) {
    save();
    publish();
  }
}

bool TaskExecutor::matches(const std::string & id, uint64_t generation) const
{
  return attempt_ && journal_.latest_id == id && task().execution_epoch == generation;
}

uint64_t TaskExecutor::allocate_epoch() const
{
  if (highest_epoch_ == std::numeric_limits<uint64_t>::max()) {
    return 0;
  }
  return highest_epoch_ + 1;
}

void TaskExecutor::authorize(uint64_t epoch, uint8_t source)
{
  if (epoch == 0) {
    return;
  }
  Authorization message;
  message.stamp = now();
  message.lease_epoch = epoch;
  message.source = source;
  message.handoff_complete = true;
  authorization_->publish(message);
}

void TaskExecutor::dispatch(Attempt & execution)
{
  Nav::Goal goal;
  goal.pose.header.stamp = now();
  goal.pose.header.frame_id = "map";
  goal.pose.pose.position.x = task().x_m;
  goal.pose.pose.position.y = task().y_m;
  goal.pose.pose.orientation.z = std::sin(task().yaw_rad / 2);
  goal.pose.pose.orientation.w = std::cos(task().yaw_rad / 2);
  const auto id = task().task_id;
  const auto generation = task().execution_epoch;
  rclcpp_action::Client<Nav>::SendGoalOptions options;
  options.goal_response_callback =
    [this, id, generation](GoalHandle::SharedPtr accepted) {
      goal_reply(id, generation, std::move(accepted));
    };
  options.feedback_callback =
    [this, id, generation](GoalHandle::SharedPtr, std::shared_ptr<const Nav::Feedback> data) {
      feedback(id, generation, *data);
    };
  options.result_callback =
    [this, id, generation](const GoalHandle::WrappedResult & value) {
      result(id, generation, value);
    };
  execution.sent = true;
  execution.sent_at = Clock::now();
  try {
    nav_->async_send_goal(goal, options);
  } catch (const std::exception & error) {
    // Treat a send exception as ambiguous. Keep the vehicle locked until a result is known.
    RCLCPP_ERROR(get_logger(), "Nav2 dispatch error: %s", error.what());
    start_stop(Task::FAILED, "UPSTREAM_FAILED");
  }
}

void TaskExecutor::goal_reply(const std::string & id, uint64_t generation, GoalHandle::SharedPtr goal)
{
  if (!matches(id, generation)) {
    return;
  }
  auto & execution = *attempt_;
  if (!goal) {
    execution.settled = true;
    if (!execution.stop_result) {
      start_stop(Task::FAILED, "NAV2_REJECTED");
    }
    return;
  }
  execution.goal = std::move(goal);
  if (execution.stop_result) {
    advance_stop();
  } else if (estop()) {
    start_stop(Task::WAIT_ESTOP, "ESTOP_ACTIVE");
  } else if (const auto error = start_error(task().binding)) {
    start_stop(Task::FAILED, error);
  } else {
    execution.grant = allocate_epoch();
    if (execution.grant == 0) {
      start_stop(Task::FAILED, "AUTHORIZATION_EPOCH_EXHAUSTED");
      return;
    }
    highest_epoch_ = execution.grant;
    execution.granted_at = Clock::now();
    transition(Task::RUNNING, "NAV2_GOAL_ACCEPTED");
    if (!storage_failed_) {
      authorize(execution.grant, Authorization::NAVIGATION);
    }
  }
}

void TaskExecutor::feedback(const std::string & id, uint64_t generation, const Nav::Feedback & fb)
{
  if (!matches(id, generation) || attempt_->stop_result || task().status != Task::RUNNING) {
    return;
  }
  const auto elapsed = rclcpp::Duration(fb.navigation_time).nanoseconds();
  if (elapsed <= attempt_->last_feedback_ns) {
    return;
  }
  attempt_->last_feedback_ns = elapsed;
  task().has_feedback = true;
  ++task().feedback_seq;
  task().feedback_at = now();
  task().distance_remaining_m = fb.distance_remaining;
  task().eta_s = rclcpp::Duration(fb.estimated_time_remaining).seconds();
  task().recoveries = fb.number_of_recoveries;
  publish();
}

void TaskExecutor::result(
  const std::string & id, uint64_t generation, const GoalHandle::WrappedResult & value)
{
  if (!matches(id, generation)) {
    return;
  }
  auto & execution = *attempt_;
  execution.settled = true;
  execution.goal.reset();
  // A stopped execution can complete its handshake, but cannot overwrite its business outcome.
  if (execution.stop_result) {
    return;
  }
  if (value.result) {
    task().nav2_error_code = value.result->error_code;
    task().nav2_error_message = value.result->error_msg.substr(0, 1024);
  }
  const bool success = value.code == rclcpp_action::ResultCode::SUCCEEDED && value.result &&
    value.result->error_code == Nav::Result::NONE;
  start_stop(success ? Task::SUCCEEDED : Task::FAILED, success ? "NAV2_SUCCEEDED" : "UPSTREAM_FAILED");
}

void TaskExecutor::start_stop(uint8_t outcome, const char * reason, bool record)
{
  auto & execution = *attempt_;
  if (!execution.stop_result) {
    execution.stopped_at = Clock::now();
    execution.revoke = allocate_epoch();
    highest_epoch_ = std::max(highest_epoch_, execution.revoke);
  }
  execution.stop_result = outcome;
  execution.stop_reason = reason;
  if (!execution.sent) {
    execution.settled = true;
  }
  authorize(execution.revoke, Authorization::NONE);
  const auto state = outcome == Task::WAIT_ESTOP ? Task::WAIT_ESTOP :
    outcome == Task::CANCELED ? Task::CANCELING : task().status;
  transition(state, reason, record);
}

bool TaskExecutor::accepted_arbiter(uint64_t epoch) const
{
  return epoch != 0 && fresh(arbiter_, drive_timeout_) && arbiter_->message.lease_epoch == epoch &&
         arbiter_->message.state == Arbiter::LOCKED && arbiter_->message.source == Authorization::NONE;
}

void TaskExecutor::advance_stop()
{
  auto & execution = *attempt_;
  if (arbiter_ && arbiter_->message.lease_epoch > execution.revoke) {
    execution.revoke = allocate_epoch();
    execution.zero_confirm_ns = 0;
    highest_epoch_ = std::max(highest_epoch_, execution.revoke);
  }
  authorize(execution.revoke, Authorization::NONE);
  if (execution.goal && !execution.settled && Clock::now() >= execution.cancel_at) {
    execution.cancel_at = Clock::now() + Millis(500);
    try {
      nav_->async_cancel_goal(execution.goal);
    } catch (const rclcpp_action::exceptions::UnknownGoalHandleError &) {
      // Result may be queued. Stop confirmation still requires the terminal callback.
    }
  }
  const bool locked = accepted_arbiter(execution.revoke);
  if (locked && execution.zero_confirm_ns == 0) {
    execution.zero_confirm_ns = stamp_ns(arbiter_->message.stamp);
  }
  if (!execution.settled || !locked || !stopped() ||
    stamp_ns(drive_->message.stamp) <= execution.zero_confirm_ns)
  {
    if (Clock::now() - execution.stopped_at >= stop_timeout_) {
      transition(task().status, "STOP_UNCONFIRMED");
    }
    return;
  }
  if (execution.stop_result == Task::WAIT_ESTOP) {
    transition(Task::WAIT_ESTOP, "ESTOP_WAIT_EXPLICIT_RESUME");
    return;
  }
  const auto outcome = execution.stop_result;
  const auto reason = task().reason == "STOP_UNCONFIRMED" ?
    (outcome == Task::CANCELED ? "CANCELED_AFTER_STOP" : execution.stop_reason) : task().reason;
  attempt_.reset();
  transition(outcome, reason.c_str());
}

void TaskExecutor::tick()
{
  const auto time = now().nanoseconds();
  if (last_ros_ns_ != 0 && time < last_ros_ns_) {
    drive_.reset();
    readiness_.reset();
    lease_.reset();
    arbiter_.reset();
  }
  last_ros_ns_ = time;
  if (!attempt_) {
    return;
  }
  auto & execution = *attempt_;
  if (execution.stop_result) {
    if (execution.stop_result == Task::WAIT_ESTOP && fresh(readiness_, readiness_timeout_) &&
      readiness_->message.binding != task().binding)
    {
      start_stop(Task::FAILED, "MAP_BINDING_MISMATCH");
    }
    advance_stop();
    return;
  }

  const auto since = Clock::now();
  if (estop()) {
    start_stop(Task::WAIT_ESTOP, "ESTOP_ACTIVE");
  } else if (storage_failed_ || !fresh(drive_, drive_timeout_) || !drive_->message.healthy ||
    !fresh(arbiter_, drive_timeout_) || !arbiter_->message.health_fresh)
  {
    start_stop(Task::FAILED, storage_failed_ ? "STORAGE_FAILED" : "DRIVE_UNAVAILABLE");
  } else if (const auto why = readiness_error(task().binding)) {
    start_stop(Task::FAILED, why);
  } else if (since - execution.started >= task_timeout_) {
    start_stop(Task::FAILED, "TIMEOUT");
  } else if (!execution.sent) {
    if (const auto error = start_error(task().binding)) {
      start_stop(Task::FAILED, error);
    } else {
      dispatch(execution);
    }
  } else if (!execution.goal && !execution.settled && since - execution.sent_at >= action_timeout_) {
    start_stop(Task::FAILED, "NAV2_GOAL_RESPONSE_TIMEOUT");
  } else if (execution.grant) {
    const auto & reported = arbiter_->message;
    if (reported.lease_epoch > execution.grant ||
      (reported.lease_epoch == execution.grant && reported.source != Authorization::NAVIGATION) ||
      (reported.lease_epoch < execution.grant && since - execution.granted_at >= arbiter_timeout_))
    {
      start_stop(Task::FAILED, "ARBITER_AUTHORIZATION_LOST");
    } else {
      authorize(execution.grant, Authorization::NAVIGATION);
    }
  }
}
bool TaskExecutor::estop() const
{
  return (drive_ && drive_->message.emergency_stop) ||
         (arbiter_ && arbiter_->message.estop_latched);
}

bool TaskExecutor::stopped() const
{
  return fresh(drive_, drive_timeout_) && drive_->message.healthy && drive_->message.standstill;
}

const char * TaskExecutor::readiness_error(const msg::MapBinding & binding) const
{
  if (!fresh(readiness_, readiness_timeout_)) {
    return "NOT_READY";
  }
  const auto & r = readiness_->message;
  if (!valid_binding(r.binding) || r.binding != binding) {
    return "MAP_BINDING_MISMATCH";
  }
  if (!r.tf_ready) {
    return "TF_STALE";
  }
  if (!r.localization_ready || !r.costmap_ready || !r.navigation_ready ||
    !nav_->action_server_is_ready())
  {
    return "NOT_READY";
  }
  return nullptr;
}

const char * TaskExecutor::start_error(const msg::MapBinding & binding) const
{
  if (const auto invalid = readiness_error(binding)) {
    return invalid;
  }
  if (estop()) {
    return "ESTOP_ACTIVE";
  }
  if (!stopped() || !fresh(arbiter_, drive_timeout_) || !arbiter_->message.health_fresh ||
    !arbiter_->message.standstill_confirmed || arbiter_->message.state != Arbiter::LOCKED ||
    arbiter_->message.source != Authorization::NONE)
  {
    return "NOT_READY";
  }
  return nullptr;
}

const char * TaskExecutor::resume_error(const Task & selected) const
{
  if (storage_failed_ || recovery_required_) {
    return storage_failed_ ? "STORAGE_FAILED" : "RECOVERY_REQUIRED";
  }
  if (selected.status == Task::FAILED && selected.reason == "MAP_BINDING_MISMATCH") {
    return "MAP_BINDING_MISMATCH";
  }
  if (selected.task_id != journal_.latest_id || selected.status != Task::WAIT_ESTOP || !attempt_) {
    return "TASK_NOT_WAITING_ESTOP";
  }
  if (!fresh(drive_, drive_timeout_) || !fresh(arbiter_, drive_timeout_) ||
    !arbiter_->message.health_fresh)
  {
    return "DRIVE_FEEDBACK_STALE";
  }
  if (drive_->message.emergency_stop) {
    return "ESTOP_ACTIVE";
  }
  if (arbiter_->message.estop_latched) {
    return "ESTOP_LATCHED";
  }
  if (!drive_->message.healthy) {
    return "DRIVE_UNAVAILABLE";
  }
  if (const auto error = readiness_error(selected.binding)) {
    return error;
  }
  if (!attempt_->settled) {
    return "WAITING_FOR_GOAL_TERMINATION";
  }
  if (!accepted_arbiter(attempt_->revoke) || attempt_->zero_confirm_ns == 0) {
    return "WAITING_FOR_LOCK_ZERO";
  }
  if (!stopped() || !arbiter_->message.standstill_confirmed ||
    stamp_ns(drive_->message.stamp) <= attempt_->zero_confirm_ns)
  {
    return "WAITING_FOR_STANDSTILL";
  }
  return nullptr;
}

bool TaskExecutor::lease_matches(const Mutate::Request & req) const
{
  return fresh(lease_, lease_timeout_) && lease_->message.active && req.lease_epoch > 0 &&
         lease_->message.principal == req.principal && lease_->message.lease_id == req.lease_id &&
         lease_->message.lease_epoch == req.lease_epoch;
}

void TaskExecutor::get(const Get::Request & req, Get::Response & out) const
{
  const auto id = req.task_id.empty() ? journal_.latest_id : req.task_id;
  const auto item = journal_.tasks.find(id);
  out.found = req.vehicle_id == vehicle_id_ && item != journal_.tasks.end();
  if (out.found) {
    out.task = item->second;
    const auto reason = resume_error(out.task);
    out.resume_allowed = !reason;
    out.resume_block_reason = reason ? reason : "";
  } else {
    out.error_code = "NOT_FOUND";
  }
}

void TaskExecutor::mutate(const Mutate::Request & req, Mutate::Response & out)
{
  using Request = Mutate::Request;
  static const std::regex uuid("[a-fA-F0-9]{8}(-[a-fA-F0-9]{4}){3}-[a-fA-F0-9]{12}");
  if (req.vehicle_id != vehicle_id_ || req.principal.empty() || req.principal.size() > 64 ||
    req.lease_id.empty() || req.lease_id.size() > 64 || req.task_id.size() > 64 ||
    req.request_id.size() != 36 || !std::regex_match(req.request_id, uuid) ||
    req.binding.map_id.size() > 64 || req.binding.version.size() > 64 ||
    req.binding.localization_session_id.size() > 64 ||
    !std::isfinite(req.x_m) || !std::isfinite(req.y_m) || !std::isfinite(req.yaw_rad))
  {
    out.error_code = "INVALID_ARGUMENT";
    return;
  }
  if (storage_failed_) {
    out.error_code = "STORAGE_FAILED";
    return;
  }
  auto request_id = req.request_id;
  std::ranges::transform(request_id, request_id.begin(), [](unsigned char c) {
      return static_cast<char>(std::tolower(c));
    });
  const auto key = req.principal + "/" + request_id;
  const auto hash = fingerprint(req);
  journal_.prune();
  if (auto prior = journal_.requests.find(key); prior != journal_.requests.end()) {
    if (prior->second.fingerprint == hash) {
      out = prior->second.response;
    } else {
      out.error_code = "ID_CONFLICT";
    }
    return;
  }
  if (req.lookup_only) {
    out.error_code = "NOT_FOUND";
    return;
  }
  if (recovery_required_) {
    out.error_code = "RECOVERY_REQUIRED";
    return;
  }
  if (!lease_matches(req)) {
    out.error_code = "LEASE_EXPIRED";
    return;
  }
  if (journal_.requests.size() >= 4096 || journal_.tasks.size() >= 4096) {
    out.error_code = "QUOTA_EXCEEDED";
    return;
  }
  if (req.operation == Request::NAVIGATE_TO_POSE) {
    if (!req.task_id.empty() || !valid_binding(req.binding) ||
      req.yaw_rad < -std::numbers::pi || req.yaw_rad >= std::numbers::pi)
    {
      out.error_code = "INVALID_ARGUMENT";
      return;
    }
    if (req.expected_revision != lease_->message.revision) {
      out.error_code = "STALE_REVISION";
      return;
    }
    if (attempt_ || (!journal_.latest_id.empty() && !finished(task()))) {
      out.error_code = "TASK_BUSY";
      return;
    }
    if (const auto error = start_error(req.binding)) {
      out.error_code = error;
      return;
    }
    Task next;
    next.vehicle_id = vehicle_id_;
    next.task_id = new_id();
    next.revision = 1;
    next.execution_epoch = 1;
    next.status = Task::ACCEPTED;
    next.binding = req.binding;
    next.x_m = req.x_m;
    next.y_m = req.y_m;
    next.yaw_rad = req.yaw_rad;
    next.updated_at = now();
    next.reason = "WAITING_FOR_NAV2";
    journal_.latest_id = next.task_id;
    journal_.tasks.emplace(next.task_id, next);
    attempt_.emplace();
    out.task = next;
  } else {
    const auto found = journal_.tasks.find(req.task_id);
    if (found == journal_.tasks.end()) {
      out.error_code = "NOT_FOUND";
      return;
    }
    auto & selected = found->second;
    if (req.expected_revision != selected.revision) {
      out.error_code = "STALE_REVISION";
      return;
    }
    if (req.operation == Request::CANCEL) {
      if (!finished(selected) && attempt_ && selected.task_id == journal_.latest_id) {
        start_stop(Task::CANCELED, "CANCEL_REQUESTED", false);
      }
    } else if (req.operation == Request::RESUME) {
      if (const auto error = resume_error(selected)) {
        out.error_code = error;
        return;
      }
      attempt_.emplace();
      ++selected.execution_epoch;
      ++selected.revision;
      selected.status = Task::ACCEPTED;
      selected.reason = "WAITING_FOR_NAV2";
      selected.updated_at = now();
      selected.has_feedback = false;
      selected.nav2_error_code = 0;
      selected.nav2_error_message.clear();
    } else {
      out.error_code = "INVALID_ARGUMENT";
      return;
    }
    out.task = selected;
  }
  out.accepted = true;
  const auto created = std::chrono::duration_cast<std::chrono::seconds>(
    std::chrono::system_clock::now().time_since_epoch()).count();
  journal_.requests.emplace(key, RequestRecord{hash, out, created});
  if (!save()) {
    out = Mutate::Response();
    out.error_code = "STORAGE_FAILED";
    return;
  }
  publish();
}
}
