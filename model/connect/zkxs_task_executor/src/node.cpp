#include "zkxs_task_executor/node.hpp"
#include "zkxs_task_executor/business_processes.hpp"
#include "zkxs_task_executor/program_manager.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <iomanip>
#include <limits>
#include <numbers>
#include <random>
#include <regex>
#include <sstream>
#include <type_traits>

#include <nlohmann/json.hpp>

namespace zkxs_task_executor
{
int64_t TaskExecutor::stamp_ns(const builtin_interfaces::msg::Time & time)
{
  if (time.sec < 0 || time.nanosec >= 1000000000) {
    return 0;
  }
  return int64_t{time.sec} * 1000000000 + time.nanosec;
}

namespace
{
bool finished(const msg::TaskStatus & task)
{
  return task.status == msg::TaskStatus::SUCCEEDED || task.status == msg::TaskStatus::FAILED ||
         task.status == msg::TaskStatus::CANCELED;
}

bool automatic_drive(const zkxs_velocity_arbiter::msg::DriveSafety & drive)
{
  return !drive.board_feedback || (drive.board_online && drive.state_fresh &&
    drive.mode_valid && drive.automatic_mode && !drive.parking_mode);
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
  auto value = nlohmann::json::array({r.operation, r.vehicle_id, r.expected_revision, r.lease_id,
    r.lease_epoch, r.task_id, b.kind, b.map_id, b.version, b.localization_session_id,
    b.coordinate_epoch, r.x_m, r.y_m, r.yaw_rad});
  if (r.operation == srv::MutateTask::Request::RESET_CONTINUE) {
    value.push_back({r.soft_generation, r.execution_epoch});
  }
  if (!r.goals.empty()) {
    auto points = nlohmann::json::array();
    for (const auto & goal : r.goals) {
      points.push_back({goal.x_m, goal.y_m, goal.yaw_rad});
    }
    value.push_back(std::move(points));
  }
  if (!r.path.empty()) {
    auto points = nlohmann::json::array();
    for (const auto & point : r.path) {
      points.push_back({point.x_m, point.y_m, point.yaw_rad});
    }
    value.push_back(std::move(points));
  }
  return value.dump();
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
  highest_epoch_ = journal_.authorization_floor;
  const auto reliable = rclcpp::QoS(1).reliable().durability_volatile();
  nav_ = rclcpp_action::create_client<Nav>(this, "/navigate_to_pose");
  through_ = rclcpp_action::create_client<Through>(this, "/navigate_through_poses");
  authorization_ = create_publisher<Authorization>("/control/speed_authorization", reliable);
  status_ = create_publisher<Task>("/task_executor/status", rclcpp::QoS(1).reliable().transient_local());
  view_ = create_publisher<msg::TaskView>(
    "/task_executor/view", rclcpp::QoS(64).reliable().transient_local());
  navigation_activity_ = create_publisher<msg::NavigationActivity>(
    "/task_executor/navigation_activity", reliable);
  lease_sub_ = create_subscription<msg::ControlLease>(
    "/task_executor/control_lease", reliable, [this](msg::ControlLease::ConstSharedPtr data) {
      if (lease_ && data->revision < lease_->message.revision) {
        return;
      }
      update(lease_, *data, lease_timeout_);
      observe_estop();
    });
  drive_sub_ = create_subscription<Drive>(
    "/control/drive_safety", rclcpp::QoS(10).reliable().durability_volatile(),
    [this](Drive::ConstSharedPtr data) {
      update(drive_, *data, drive_timeout_);
      observe_estop();
      if (maps_) {
        maps_->observe_drive(data);
      }
    });
  arbiter_sub_ = create_subscription<Arbiter>(
    "/control/arbiter_status", reliable, [this](Arbiter::ConstSharedPtr data) {
      update(arbiter_, *data, drive_timeout_);
      if (arbiter_) {
        highest_epoch_ = std::max(highest_epoch_, arbiter_->message.lease_epoch);
      }
      observe_estop();
      if (maps_) {
        maps_->observe_arbiter(data);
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
    monitor_restart();
    if (task().reason == "RECOVERY_REQUIRED") {
      publish();  // A second restart must also populate the transient-local view.
    } else {
      transition(task().status, "RECOVERY_REQUIRED");
    }
  } else {
    publish();
  }
  timer_ = create_wall_timer(Millis(100), [this] {
      if (maps_) {
        update(readiness_, maps_->publish(), readiness_timeout_);
      }
      tick();
      publish_view();
      msg::NavigationActivity navigation;
      navigation.stamp = now();
      navigation.vehicle_id = vehicle_id_;
      if (recovery_required_) {
        navigation.activity = "UNKNOWN";
      } else if (attempt_ && !attempt_->settled &&
        !std::holds_alternative<std::monostate>(attempt_->goal))
      {
        navigation.activity = "ACTIVE";
      } else if (!journal_.latest_id.empty() && !finished(task())) {
        navigation.activity = "PENDING";
      } else {
        navigation.activity = "IDLE";
      }
      navigation_activity_->publish(navigation);
    });
}

void TaskExecutor::configure_maps()
{
  if (!declare_parameter("enable_map_management", false)) {
    readiness_sub_ = create_subscription<msg::Readiness>(
      "/task_executor/readiness", rclcpp::QoS(1).reliable().durability_volatile(),
      [this](msg::Readiness::ConstSharedPtr data) {
        if (readiness_ && data->binding.coordinate_epoch < readiness_->message.binding.coordinate_epoch) {
          return;
        }
        update(readiness_, *data, readiness_timeout_);
      });
    return;
  }
  maps_ = std::make_unique<MapCoordinator>(*this);
  using Map = srv::BeginMapJob;
  map_server_ = create_service<Map>("~/begin_map_job",
    [this](Map::Request::SharedPtr request, Map::Response::SharedPtr response) {
      const bool change_binding = request->job.type == "map_load" ||
        request->job.type == "initial_pose" || request->job.type == "localization_mode";
      const bool stopped_route = change_binding && attempt_ && task().status == Task::BLOCKED &&
        attempt_->settled && accepted_arbiter(attempt_->revoke) && stopped() &&
        arbiter_->message.standstill_confirmed;
      if (request->vehicle_id != vehicle_id_) {
        response->error_code = "INVALID_ARGUMENT";
      } else if (maps_->knows(request->job.job_id)) {
        response->accepted = true;
      } else if (request->lookup_only) {
        response->error_code = "NOT_FOUND";
      } else if (storage_failed_ || recovery_required_) {
        response->error_code = storage_failed_ ? "STORAGE_FAILED" : "RECOVERY_REQUIRED";
      } else if (!fresh(lease_, lease_timeout_) || !lease_->message.active ||
        lease_->message.principal != request->principal ||
        lease_->message.lease_id != request->lease_id ||
        lease_->message.lease_epoch != request->lease_epoch)
      {
        response->error_code = "LEASE_EXPIRED";
      } else if (lease_->message.revision != request->expected_revision) {
        response->error_code = "STALE_REVISION";
       } else if (business_ && programs_->busy()) {
         response->error_code = "PROGRAM_BUSY";
      } else if (teleop_ || vision_ || (!stopped_route &&
        (attempt_ || (!journal_.latest_id.empty() && !finished(task())))))
      {
        response->error_code = "TASK_BUSY";
      } else {
        try {
          response->error_code = maps_->begin(request->job);
          response->accepted = response->error_code.empty();
          if (response->accepted) {
            if (stopped_route) {
              attempt_.reset();
              transition(Task::FAILED, "MAP_BINDING_MISMATCH");
            }
            update(readiness_, maps_->publish(), readiness_timeout_);
          }
        } catch (const std::exception & error) {
          RCLCPP_ERROR(get_logger(), "Map admission failed: %s", error.what());
          response->error_code = "UPSTREAM_FAILED";
        }
      }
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

bool TaskExecutor::save()
{
  try {
    journal_.authorization_floor = highest_epoch_;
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
  const uint64_t eligible = !continue_error(task()) ? attempt_->soft_generation : 0;
  if (task_changed || current != last_resume_block_ || eligible || last_eligible_) {
    last_eligible_ = eligible;
    last_resume_block_ = current;
    msg::TaskView view;
    view.task = task();
    if (eligible) {
      view.soft_continue_generation = eligible;
      view.reset_request_id = arbiter_->message.continue_request_id;
      view.eligibility_sample_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
        Clock::now().time_since_epoch()).count();
    }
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

void TaskExecutor::configure_follow_path()
{
  if (declare_parameter("enable_follow_path", false)) {
    path_tf_ = std::make_shared<tf2_ros::Buffer>(get_clock());
    path_tf_listener_ = std::make_unique<tf2_ros::TransformListener>(
      *path_tf_, shared_from_this(), false);
    follow_ = rclcpp_action::create_client<Follow>(this, "/follow_path");
    route_planner_ = rclcpp_action::create_client<Plan>(this, "/compute_path_to_pose");
  }
}

void TaskExecutor::confirm_path_progress()
{
  double x, y;
  if (!route_position(x, y)) {return;}
  auto & line = task();
  auto & progress = attempt_->route;
  if (!progress.anchored) {
    progress.anchor_x = x;
    progress.anchor_y = y;
    progress.anchored = true;
  }
  const double move = std::hypot(x - progress.anchor_x, y - progress.anchor_y);
  if (move >= 0.005) {
    progress.credit = std::min(0.20, progress.credit + 1.6 * move);
    progress.anchor_x = x;
    progress.anchor_y = y;
  }
  // A tight turn may miss an individual sampled vertex. Project onto the
  // next short arc only; nearest-point search over a loop would skip legs.
  const auto first = line.path_segment;
  const double initial = line.path_fraction;
  double arc = 0., used = 0., best = 0.20;
  for (std::size_t i = first; i + 1 < line.path.size() && arc < progress.credit; ++i) {
    const auto & a = line.path[i];
    const auto & b = line.path[i + 1];
    const double dx = b.x_m - a.x_m, dy = b.y_m - a.y_m;
    const double length = std::hypot(dx, dy);
    const double from = i == first ? initial : 0.;
    const double until = std::min(1., from + (progress.credit - arc) / length);
    const double fraction = std::clamp(((x - a.x_m) * dx + (y - a.y_m) * dy) /
      (length * length), from, until);
    const double error = std::hypot(x - std::lerp(a.x_m, b.x_m, fraction),
      y - std::lerp(a.y_m, b.y_m, fraction));
    if (error < best) {
      best = error;
      used = arc + length * (fraction - from);
      line.path_segment = static_cast<uint16_t>(i);
      line.path_fraction = fraction;
    }
    arc += length * (1. - from);
  }
  progress.credit = std::max(0., progress.credit - used);
  if (line.path_fraction >= 1. && static_cast<std::size_t>(line.path_segment) + 2 < line.path.size()) {
    ++line.path_segment;
    line.path_fraction = 0.;
  }
}

void TaskExecutor::authorize(uint64_t epoch, uint8_t source, uint64_t continue_generation)
{
  if (epoch == 0) {
    return;
  }
  Authorization message;
  message.stamp = now();
  message.lease_epoch = epoch;
  message.source = source;
  message.handoff_complete = !recovery_required_;
  message.continue_estop_generation = continue_generation;
  authorization_->publish(message);
}

void TaskExecutor::dispatch(Attempt & execution)
{
  const auto stamp = now();
  const auto pose = [&stamp](double x, double y, double yaw) {
      geometry_msgs::msg::PoseStamped result;
      result.header.stamp = stamp;
      result.header.frame_id = "map";
      result.pose.position.x = x;
      result.pose.position.y = y;
      result.pose.orientation.z = std::sin(yaw / 2);
      result.pose.orientation.w = std::cos(yaw / 2);
      return result;
    };
  try {
    if (!task().path.empty() && !prepare_route(execution)) {return;}
    execution.sent = true;
    execution.sent_at = Clock::now();
    if (!task().path.empty()) {
      Follow::Goal goal;
      goal.controller_id = "FollowPath";
      goal.goal_checker_id = "goal_checker";
      goal.progress_checker_id = "progress_checker";
      if (execution.route.leg != RouteLeg::Original) {
        goal.path = execution.route.connector;
        goal.path.header.stamp = stamp;
        send_goal(*follow_, goal);
        return;
      }
      goal.path.header.stamp = stamp;
      goal.path.header.frame_id = "map";
      const auto & a = task().path[task().path_segment];
      const auto & b = task().path[task().path_segment + 1];
      const auto fraction = std::min(0.999, task().path_fraction);
      const auto heading = std::remainder(b.yaw_rad - a.yaw_rad, 2 * std::numbers::pi);
      goal.path.poses.push_back(pose(std::lerp(a.x_m, b.x_m, fraction),
        std::lerp(a.y_m, b.y_m, fraction), a.yaw_rad + fraction * heading));
      for (std::size_t index = task().path_segment + 1; index < task().path.size(); ++index) {
        const auto & point = task().path[index];
        goal.path.poses.push_back(pose(point.x_m, point.y_m, point.yaw_rad));
      }
      send_goal(*follow_, goal);
    } else if (task().goals.empty()) {
      Nav::Goal goal;
      goal.pose = pose(task().x_m, task().y_m, task().yaw_rad);
      if (task().continuous_follow) {
        goal.behavior_tree = fleet_tree_;
      }
      send_goal(*nav_, goal);
    } else {
      Through::Goal goal;
      execution.first_goal = task().next_goal_index;
      for (auto i = execution.first_goal; i < task().goals.size(); ++i) {
        const auto & point = task().goals[i];
        goal.poses.push_back(pose(point.x_m, point.y_m, point.yaw_rad));
      }
      send_goal(*through_, goal);
    }
  } catch (const std::exception & error) {
    RCLCPP_ERROR(get_logger(), "Nav2 dispatch error: %s", error.what());
    start_stop(Task::FAILED, "UPSTREAM_FAILED");
  }
}

template<class Action>
void TaskExecutor::send_goal(rclcpp_action::Client<Action> & client, const typename Action::Goal & goal)
{
  using Handle = rclcpp_action::ClientGoalHandle<Action>;
  const auto id = task().task_id;
  const auto generation = task().execution_epoch;
  const auto serial = ++attempt_->action_serial;
  typename rclcpp_action::Client<Action>::SendGoalOptions options;
  options.goal_response_callback =
    [this, id, generation, serial](typename Handle::SharedPtr accepted) {
      if (!matches(id, generation) || attempt_->action_serial != serial) {return;}
      goal_reply(id, generation, accepted ? ActiveGoal(std::move(accepted)) : ActiveGoal{});
    };
  options.feedback_callback =
    [this, id, generation, serial](typename Handle::SharedPtr,
      std::shared_ptr<const typename Action::Feedback> data) {
      if (!matches(id, generation) || attempt_->action_serial != serial) {return;}
      feedback(id, generation, *data);
    };
  options.result_callback =
    [this, id, generation, serial](const typename Handle::WrappedResult & value) {
      if (!matches(id, generation) || attempt_->action_serial != serial) {return;}
      result(id, generation, value.code, bool(value.result),
        value.result ? value.result->error_code : 0,
        value.result ? value.result->error_msg : std::string{});
    };
  client.async_send_goal(goal, options);
}

void TaskExecutor::goal_reply(const std::string & id, uint64_t generation, ActiveGoal goal)
{
  if (!matches(id, generation)) {
    return;
  }
  auto & execution = *attempt_;
  if (std::holds_alternative<std::monostate>(goal)) {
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
  } else if (!task().path.empty() && !route_authorized()) {
    start_stop(Task::FAILED, "LEASE_EXPIRED");
  } else if (const auto guard = follow_guard_error()) {
    start_stop(Task::BLOCKED, guard);
  } else if (execution.goal_rechecks && !same_goal_owner()) {
    start_stop(Task::FAILED, "LEASE_EXPIRED");
  } else if (const auto error = start_error(task().binding, !task().goals.empty(), !task().path.empty())) {
    start_stop(Task::FAILED, error);
  } else {
    execution.grant = allocate_epoch();
    if (execution.grant == 0) {
      start_stop(Task::FAILED, "AUTHORIZATION_EPOCH_EXHAUSTED");
      return;
    }
    highest_epoch_ = execution.grant;
    execution.granted_at = Clock::now();
    const auto leg = execution.route.leg;
    if (leg == RouteLeg::Bypass) {
      task().nav2_error_code = 0;
      task().nav2_error_message.clear();
    }
    transition(Task::RUNNING, leg == RouteLeg::Entry ? "ROUTE_APPROACH" :
      leg == RouteLeg::Bypass ? "ROUTE_BYPASS" : "NAV2_GOAL_ACCEPTED");
    // Journal fsync may outlive a short reference. Recheck before issuing motion authority.
    if (const auto guard = follow_guard_error()) {
      start_stop(Task::BLOCKED, guard);
    } else if (execution.goal_rechecks && !same_goal_owner()) {
      start_stop(Task::FAILED, "LEASE_EXPIRED");
    } else if (!storage_failed_) {
      authorize(execution.grant, Authorization::NAVIGATION);
    }
  }
}

template<class Feedback>
void TaskExecutor::feedback(const std::string & id, uint64_t generation, const Feedback & fb)
{
  if (!matches(id, generation) || attempt_->stop_result || task().status != Task::RUNNING) {
    return;
  }
  const auto elapsed = [&] {
      if constexpr (std::is_same_v<Feedback, Follow::Feedback>) {
        return now().nanoseconds();
      } else {
        return rclcpp::Duration(fb.navigation_time).nanoseconds();
      }
    }();
  if (elapsed <= attempt_->last_feedback_ns) {
    return;
  }
  attempt_->last_feedback_ns = elapsed;
  task().has_feedback = true;
  ++task().feedback_seq;
  task().feedback_at = now();
  if constexpr (std::is_same_v<Feedback, Follow::Feedback>) {
    task().distance_remaining_m = std::isfinite(fb.distance_to_goal) ? fb.distance_to_goal : 0.;
    task().controller_speed_mps = std::isfinite(fb.speed) ? fb.speed : 0.;
    if (attempt_->route.leg == RouteLeg::Original) {confirm_path_progress();}
  } else {
    task().distance_remaining_m = fb.distance_remaining;
    task().eta_s = rclcpp::Duration(fb.estimated_time_remaining).seconds();
    task().recoveries = fb.number_of_recoveries;
  }
  if constexpr (std::is_same_v<Feedback, Through::Feedback>) {
    const auto count = task().goals.size();
    const auto remaining = fb.number_of_poses_remaining;
    if (remaining >= 0 && static_cast<std::size_t>(remaining) <= count - attempt_->first_goal) {
      task().remaining_poses = remaining;
      // Zero means the final point is still the only conservative resume target.
      const auto next = std::min(count - 1, count - static_cast<std::size_t>(remaining));
      task().next_goal_index = std::max<std::size_t>(task().next_goal_index, next);
    }
  }
  publish();
}

void TaskExecutor::result(
  const std::string & id, uint64_t generation, rclcpp_action::ResultCode code,
  bool has_result, uint16_t error, std::string message)
{
  if (!matches(id, generation)) {
    return;
  }
  auto & execution = *attempt_;
  execution.settled = true;
  execution.goal = std::monostate{};
  // A stopped execution can complete its handshake, but cannot overwrite its business outcome.
  if (execution.stop_result) {
    return;
  }
  if (has_result) {
    task().nav2_error_code = error;
    task().nav2_error_message = message.substr(0, 1024);
  }
  // GOAL_OCCUPIED is a terminal Nav2 result, not a motion command.
  // Allow three bounded planning windows for the SAME single-point task.
  // Between windows relinquish authorization and complete a fresh stop
  // handshake. Never lengthen the first-command or stopped-motion watchdog.
  if (has_result && code == rclcpp_action::ResultCode::ABORTED && error == 206 &&
    task().status == Task::RUNNING && task().goals.empty() && task().path.empty() &&
    !task().continuous_follow && execution.goal_rechecks < 2 && same_goal_owner() &&
    !estop() && !storage_failed_ && Clock::now() - execution.started < task_timeout_)
  {
    ++execution.goal_rechecks;
    start_stop(Task::RUNNING, "WAITING_FOR_GOAL_CLEARANCE");
    return;
  }
  const bool success = code == rclcpp_action::ResultCode::SUCCEEDED && has_result && error == 0;
  const bool blocked = !task().path.empty() && has_result &&
    code == rclcpp_action::ResultCode::ABORTED &&
    (error == Follow::Result::PATIENCE_EXCEEDED || error == Follow::Result::FAILED_TO_MAKE_PROGRESS ||
    error == Follow::Result::NO_VALID_CONTROL || error == Follow::Result::CONTROLLER_TIMED_OUT);
  if (!task().path.empty()) {
    auto & route = execution.route;
    if (success && route.leg == RouteLeg::Original) {
      task().path_segment = static_cast<uint16_t>(task().path.size() - 2);
      task().path_fraction = 1.;
    }
    if (success && route.leg != RouteLeg::Original) {
      start_stop(Task::RUNNING, "ROUTE_JOIN_STOP");
      return;
    }
    if (blocked && route.leg == RouteLeg::Original && !route.bypass_used &&
      (error == Follow::Result::PATIENCE_EXCEEDED || error == Follow::Result::NO_VALID_CONTROL) &&
      route_authorized() && select_rejoin(route))
    {
      route.bypass_used = true;
      start_stop(Task::RUNNING, "ROUTE_BYPASS_STOP");
      return;
    }
  }
  start_stop(success ? Task::SUCCEEDED : blocked ? Task::BLOCKED : Task::FAILED,
    success ? "NAV2_SUCCEEDED" : blocked ? "PATH_BLOCKED" : "UPSTREAM_FAILED");
}

void TaskExecutor::start_stop(uint8_t outcome, const char * reason, bool record)
{
  auto & execution = *attempt_;
  execution.short_stop = false;
  execution.continue_generation = 0;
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

uint8_t TaskExecutor::direct_estop_sources() const
{
  uint8_t sources = 0;
  if (drive_ && drive_->message.emergency_stop) {
    const auto & board = drive_->message;
    sources |= !board.board_feedback || (board.remote_estop_valid && board.remote_estop) ? 1 : 0;
    sources |= board.body_estop_valid && board.body_estop ? 2 : 0;
  }
  if (arbiter_ && arbiter_->message.app_soft_estop_active) {
    sources |= 4;
  }
  return sources;
}

bool TaskExecutor::active_navigation_goal() const
{
  if (!attempt_ || attempt_->settled) {
    return false;
  }
  const auto active = [](const auto & goal) {
      if (!goal) {
        return false;
      }
      const auto status = goal->get_status();
      using GoalStatus = action_msgs::msg::GoalStatus;
      return status == GoalStatus::STATUS_ACCEPTED || status == GoalStatus::STATUS_EXECUTING;
    };
  if (const auto goal = std::get_if<GoalHandle::SharedPtr>(&attempt_->goal)) {
    return active(*goal);
  }
  if (const auto goal = std::get_if<ThroughHandle::SharedPtr>(&attempt_->goal)) {
    return active(*goal);
  }
  return false;
}

void TaskExecutor::observe_estop()
{
  if (!attempt_) {
    return;
  }
  auto & execution = *attempt_;
  const auto sources = direct_estop_sources();
  if (execution.short_stop) {
    if (!short_context()) {
      execution.short_stop = false;
      transition(Task::WAIT_ESTOP, "ESTOP_WAIT_EXPLICIT_RESUME");
    }
    return;
  }
  if (!sources || execution.stop_result) {return;}
  const bool reusable = sources == 4 && task().status == Task::RUNNING &&
    !task().continuous_follow && task().path.empty() && active_navigation_goal() &&
    arbiter_ && arbiter_->message.soft_generation &&
    arbiter_->message.soft_generation == arbiter_->message.estop_generation &&
    fresh(lease_, lease_timeout_) && lease_->message.active;
  start_stop(Task::WAIT_ESTOP, reusable ? "ESTOP_SHORT_STOP" : "ESTOP_ACTIVE");
  if (reusable) {
    execution.soft_generation = arbiter_->message.soft_generation;
    execution.stopped_lease = lease_->message;
    execution.soft_until = std::min(execution.stopped_at + Millis(3000),
      Clock::time_point(std::chrono::nanoseconds(arbiter_->message.continue_until_ns)));
    execution.short_stop = short_context();
  }
}

bool TaskExecutor::short_context() const
{
  const auto & a = *attempt_;
  if (Clock::now() >= a.soft_until || !active_navigation_goal() ||
    !fresh(lease_, lease_timeout_) || !lease_->message.active ||
    (
      lease_->message.principal != a.stopped_lease.principal ||
      lease_->message.lease_id != a.stopped_lease.lease_id ||
      lease_->message.lease_epoch != a.stopped_lease.lease_epoch ||
      lease_->message.revision != a.stopped_lease.revision) ||
    !fresh(arbiter_, drive_timeout_) || !fresh(drive_, drive_timeout_) ||
    !drive_->message.healthy || drive_->message.emergency_stop ||
    !automatic_drive(drive_->message) || readiness_error(task().binding, !task().goals.empty(), false))
  {
    return false;
  }
  const auto & d = drive_->message;
  if (d.board_feedback && (!d.remote_estop_valid || d.remote_estop ||
    !d.body_estop_config_known || (d.body_estop_configured && (!d.body_estop_valid || d.body_estop))))
  {
    return false;
  }
  const auto & state = arbiter_->message;
  if (!state.health_fresh || !state.drive_healthy || state.soft_generation != a.soft_generation) {
    return false;
  }
  return state.app_soft_estop_active ?
    state.estop_latched && state.estop_active && state.estop_generation == a.soft_generation :
    !state.estop_latched && !state.estop_active && !state.continue_request_id.empty() &&
    state.estop_generation > a.soft_generation;
}

const char * TaskExecutor::continue_error(const Task & selected) const
{
  if (selected.task_id != journal_.latest_id || selected.status != Task::WAIT_ESTOP ||
    !attempt_ || !attempt_->short_stop || !short_context())
  {
    return "ESTOP_CONTINUE_EXPIRED";
  }
  // Arbiter stopped() is deliberately false during an active latch. Require a fresh
  // measured zero after NONE, and the arbiter's own standstill after explicit reset.
  if (!stopped() || (!arbiter_->message.estop_active && !arbiter_->message.standstill_confirmed) ||
    !accepted_arbiter(attempt_->revoke) || attempt_->zero_confirm_ns == 0 ||
    stamp_ns(drive_->message.stamp) <= attempt_->zero_confirm_ns)
  {
    return "WAITING_FOR_STANDSTILL";
  }
  return nullptr;
}

bool TaskExecutor::accepted_arbiter(uint64_t epoch) const
{
  return epoch != 0 && fresh(arbiter_, drive_timeout_) && arbiter_->message.lease_epoch == epoch &&
         arbiter_->message.state == Arbiter::LOCKED && arbiter_->message.source == Authorization::NONE;
}

bool TaskExecutor::same_goal_owner() const
{
  const auto & owner = attempt_->goal_owner;
  return fresh(lease_, lease_timeout_) && lease_->message.active &&
    owner.principal == lease_->message.principal &&
    owner.lease_id == lease_->message.lease_id && owner.lease_epoch == lease_->message.lease_epoch;
}

void TaskExecutor::recheck_occupied_goal(Attempt & execution)
{
  // Called only after the previous Nav2 action has settled and the arbiter
  // has acknowledged NONE with a newer stationary chassis sample.
  if (estop()) {
    start_stop(Task::WAIT_ESTOP, "ESTOP_ACTIVE");
    return;
  }
  if (!same_goal_owner() || storage_failed_ ||
      Clock::now() - execution.stopped_at >= stop_timeout_ ||
      Clock::now() - execution.started >= task_timeout_) {
    start_stop(Task::FAILED, !same_goal_owner() ? "LEASE_EXPIRED" :
      storage_failed_ ? "STORAGE_FAILED" : "TIMEOUT");
    return;
  }
  if (const auto error = start_error(task().binding, false, false)) {
    start_stop(Task::FAILED, error);
    return;
  }
  Attempt next;
  next.started = execution.started;
  next.action_serial = execution.action_serial;
  next.goal_owner = execution.goal_owner;
  next.goal_rechecks = execution.goal_rechecks;
  execution = std::move(next);
  task().nav2_error_code = 0;
  task().nav2_error_message.clear();
  task().has_feedback = false;
  transition(Task::RUNNING, "RECHECKING_GOAL");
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
  const bool locked = accepted_arbiter(execution.revoke);
  if (locked && execution.zero_confirm_ns == 0) {
    execution.zero_confirm_ns = stamp_ns(arbiter_->message.stamp);
  }
  if (execution.short_stop) {
    if (short_context()) {
      return;
    }
    execution.short_stop = false;
    transition(Task::WAIT_ESTOP, "ESTOP_WAIT_EXPLICIT_RESUME");
  }
  if (!std::holds_alternative<std::monostate>(execution.goal) && !execution.settled && Clock::now() >= execution.cancel_at) {
    execution.cancel_at = Clock::now() + Millis(500);
    try {
      if (const auto single = std::get_if<GoalHandle::SharedPtr>(&execution.goal)) {
        nav_->async_cancel_goal(*single);
      } else if (const auto through = std::get_if<ThroughHandle::SharedPtr>(&execution.goal)) {
        through_->async_cancel_goal(*through);
      } else {
        follow_->async_cancel_goal(std::get<FollowHandle::SharedPtr>(execution.goal));
      }
    } catch (const rclcpp_action::exceptions::UnknownGoalHandleError &) {
      // Result may be queued. Stop confirmation still requires the terminal callback.
    }
  }
  if (!execution.settled || !locked || !stopped() ||
    stamp_ns(drive_->message.stamp) <= execution.zero_confirm_ns)
  {
    if (Clock::now() - execution.stopped_at >= stop_timeout_) {
      transition(task().status, "STOP_UNCONFIRMED");
    }
    return;
  }
  if (execution.stop_result == Task::RUNNING && execution.goal_rechecks > 0) {
    if (arbiter_->message.standstill_confirmed) {
      recheck_occupied_goal(execution);
    }
    return;
  }
  if (execution.stop_result == Task::RUNNING) {
    switch_route_leg(execution);
    return;
  }
  if (execution.stop_result == Task::WAIT_ESTOP) {
    transition(Task::WAIT_ESTOP, "ESTOP_WAIT_EXPLICIT_RESUME");
    return;
  }
  if (execution.stop_result == Task::BLOCKED) {
    transition(Task::BLOCKED, execution.stop_reason);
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
    stop_teleop();
    if (vision_) {
      stop_vision("CLOCK_RESET");
    }
    vision_endpoint_.reset();
    restart_sent_ns_ = restart_zero_ns_ = 0;
    restart_epoch_ = 0;
    drive_.reset();
    readiness_.reset();
    lease_.reset();
    arbiter_.reset();
  }
  last_ros_ns_ = time;
  if (recovery_required_) {
    recover_interrupted();
    return;
  }
  observe_estop();
  if (vision_view_publisher_) {
    tick_vision();
  }
  if (!attempt_) {
    return;
  }
  auto & execution = *attempt_;
  if (execution.stop_result == Task::RUNNING && execution.goal_rechecks > 0) {
    if (estop()) {
      start_stop(Task::WAIT_ESTOP, "ESTOP_ACTIVE");
    } else if (!same_goal_owner() || storage_failed_ ||
      Clock::now() - execution.started >= task_timeout_ ||
      Clock::now() - execution.stopped_at >= stop_timeout_) {
      start_stop(Task::FAILED, !same_goal_owner() ? "LEASE_EXPIRED" :
        storage_failed_ ? "STORAGE_FAILED" : "TIMEOUT");
    } else if (const auto error = readiness_error(task().binding, false, false)) {
      start_stop(Task::FAILED, error);
    }
  }
  if (execution.stop_result) {
    if ((execution.stop_result == Task::WAIT_ESTOP || execution.stop_result == Task::BLOCKED) &&
      fresh(readiness_, readiness_timeout_) &&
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
  } else if (execution.goal_rechecks && !same_goal_owner()) {
    start_stop(Task::FAILED, "LEASE_EXPIRED");
  } else if (!task().path.empty() && !route_authorized())
  {
    start_stop(Task::FAILED, "LEASE_EXPIRED");
  } else if (const auto guard = follow_guard_error()) {
    start_stop(Task::BLOCKED, guard);
  } else if (storage_failed_ || !fresh(drive_, drive_timeout_) || !drive_->message.healthy ||
    !automatic_drive(drive_->message) ||
    !fresh(arbiter_, drive_timeout_) || !arbiter_->message.health_fresh)
  {
    start_stop(Task::FAILED, storage_failed_ ? "STORAGE_FAILED" : "DRIVE_UNAVAILABLE");
  } else if (const auto why = readiness_error(task().binding, !task().goals.empty(), !task().path.empty())) {
    start_stop(Task::FAILED, why);
  } else if (since - execution.started >= task_timeout_) {
    start_stop(Task::FAILED, "TIMEOUT");
  } else if (!execution.sent) {
    if (const auto error = start_error(task().binding, !task().goals.empty(), !task().path.empty())) {
      start_stop(Task::FAILED, error);
    } else {
      dispatch(execution);
    }
  } else if (std::holds_alternative<std::monostate>(execution.goal) && !execution.settled && since - execution.sent_at >= action_timeout_) {
    start_stop(Task::FAILED, "NAV2_GOAL_RESPONSE_TIMEOUT");
  } else if (execution.grant) {
    const auto & reported = arbiter_->message;
    if (reported.lease_epoch > execution.grant ||
      (reported.lease_epoch == execution.grant && reported.source != Authorization::NAVIGATION) ||
      (reported.lease_epoch < execution.grant && since - execution.granted_at >= arbiter_timeout_))
    {
      start_stop(Task::FAILED, "ARBITER_AUTHORIZATION_LOST");
    } else {
      if (reported.lease_epoch == execution.grant && !reported.estop_latched) {
        execution.continue_generation = 0;
      }
      authorize(execution.grant, Authorization::NAVIGATION, execution.continue_generation);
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
  return fresh(drive_, drive_timeout_) && drive_->message.healthy && drive_->message.standstill &&
         (!drive_->message.board_feedback || drive_->message.standstill_valid);
}

const char * TaskExecutor::readiness_error(const msg::MapBinding & binding, bool through, bool follow) const
{
  if (maps_ && maps_->busy()) {
    return "NOT_READY";
  }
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
    !(follow ? follow_ && follow_->action_server_is_ready() :
    through ? through_->action_server_is_ready() : nav_->action_server_is_ready()))
  {
    return "NOT_READY";
  }
  return nullptr;
}

const char * TaskExecutor::start_error(const msg::MapBinding & binding, bool through, bool follow) const
{
  if (const auto invalid = readiness_error(binding, through, follow)) {
    return invalid;
  }
  if (estop()) {
    return "ESTOP_ACTIVE";
  }
  if (!stopped() || !automatic_drive(drive_->message) ||
    !fresh(arbiter_, drive_timeout_) || !arbiter_->message.health_fresh ||
    !arbiter_->message.standstill_confirmed || arbiter_->message.state != Arbiter::LOCKED ||
    arbiter_->message.source != Authorization::NONE)
  {
    return "NOT_READY";
  }
  return nullptr;
}

const char * TaskExecutor::resume_error(const Task & selected) const
{
  if (storage_failed_) {return "STORAGE_FAILED";}
  if (recovery_required_ && selected.task_id == journal_.latest_id) {return restart_wait_;}
  if (selected.status == Task::FAILED && selected.reason == "MAP_BINDING_MISMATCH") {
    return "MAP_BINDING_MISMATCH";
  }
  if (selected.task_id != journal_.latest_id ||
    (selected.status != Task::WAIT_ESTOP && selected.status != Task::BLOCKED) || !attempt_) {
    return "TASK_NOT_WAITING_ESTOP";
  }
  if (selected.continuous_follow && (!fleet_reference_ || !fresh(lease_, lease_timeout_) ||
    !lease_->message.active || lease_->message.principal != fleet_reference_->last.principal ||
    lease_->message.lease_id != fleet_reference_->last.lease_id ||
    lease_->message.lease_epoch != fleet_reference_->last.lease_epoch))
  {
    return "LEASE_EXPIRED";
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
  if (attempt_->short_stop) {
    return "ESTOP_SHORT_STOP";
  }
  if (!drive_->message.healthy || !automatic_drive(drive_->message)) {
    return "DRIVE_UNAVAILABLE";
  }
  if (const auto error = readiness_error(selected.binding, !selected.goals.empty(), !selected.path.empty())) {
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

TaskExecutor::~TaskExecutor() = default;

void TaskExecutor::configure_program()
{
  programs_ = std::make_unique<ProgramManager>(*this, vehicle_id_,
      [this](const ProgramManager::Action::Request & req) {
        return fresh(lease_, lease_timeout_) && lease_->message.active && req.lease_epoch > 0 &&
               lease_->message.principal == req.principal && lease_->message.lease_id == req.lease_id &&
               lease_->message.lease_epoch == req.lease_epoch;
      });
  if (declare_parameter("enable_business_process_control", false)) {
    business_ = std::make_unique<BusinessProcesses>(*this);
    programs_->register_handlers(
      [this] {return business_->start();}, [this] {return business_->stop();});
    programs_->supervise(
      [this](const auto & req) {return prepare_program(req);},
      [this] {return business_->observe();},
      [this](bool available) {
        if (recovery_required_) {
          navigation_restarted_ = available;
          restart_zero_ns_ = 0;
          for (auto & action : restart_actions_) {action.matched_new_server.reset();}
        }
        if (maps_) {
          maps_->set_business_available(available);
        }
      });
  }
}

std::optional<std::string> TaskExecutor::prepare_program(const srv::ProgramAction::Request & req)
{
  if (req.action == "start") {
    if (recovery_required_ && std::ranges::any_of(restart_actions_, [this](const auto & action) {
        return !get_publishers_info_by_topic(action.subscription->get_topic_name()).empty();
      }))
    {
      return "PROGRAM_PROCESS_CONFLICT";
    }
    if (vision_) {
      return "VISION_BUSY";
    }
    if (maps_ && maps_->busy()) {
      return "MAP_JOB_BUSY";
    }
    return std::string{};
  }
  if (program_stop_deadline_ == Clock::time_point{}) {
    if (maps_) {
      const auto error = maps_->confirm_program_stop(req.mapping_disposition);
      if (!error.empty()) {
        return error;
      }
    }
    // A failed partial startup must still be stoppable. During recovery reuse
    // its NONE epoch instead of racing it with the normal program-stop epoch.
    if (recovery_required_) {
      if (!restart_locked() || !restart_zero_ns_ || !stopped() ||
        !arbiter_->message.standstill_confirmed ||
        stamp_ns(drive_->message.stamp) <= restart_zero_ns_)
      {
        return "PROGRAM_STOP_UNCONFIRMED";
      }
      if (maps_) {maps_->set_business_available(false);}
      return std::string{};
    }
    stop_teleop();
    if (vision_ && vision_->target) {
      stop_vision("PROGRAM_BUSY");
    }
    if (attempt_) {
      start_stop(Task::CANCELED, "CANCELED_FOR_PROGRAM_CONTROL");
    }
    program_stop_deadline_ = Clock::now() + stop_timeout_;
  }
  if (!attempt_ && !vision_) {
    if (!program_zero_epoch_ ||
      (arbiter_ && arbiter_->message.lease_epoch > program_zero_epoch_))
    {
      program_zero_epoch_ = allocate_epoch();
      highest_epoch_ = std::max(highest_epoch_, program_zero_epoch_);
      program_zero_stamp_ = 0;
    }
    authorize(program_zero_epoch_, Authorization::NONE);
    if (accepted_arbiter(program_zero_epoch_)) {
      if (program_zero_stamp_ == 0) {
        program_zero_stamp_ = stamp_ns(arbiter_->message.stamp);
      }
      if (stopped() && arbiter_->message.standstill_confirmed &&
        stamp_ns(drive_->message.stamp) > program_zero_stamp_)
      {
        program_stop_deadline_ = {};
        program_zero_epoch_ = 0;
        if (maps_) {
          maps_->set_business_available(false);
        }
        return std::string{};
      }
    }
  }
  if (Clock::now() >= program_stop_deadline_) {
    program_stop_deadline_ = {};
    program_zero_epoch_ = 0;
    return "PROGRAM_STOP_UNCONFIRMED";
  }
  return std::nullopt;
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

void TaskExecutor::mutate(
  const Mutate::Request & req, Mutate::Response & out, const Fleet::Request * fleet)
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
  auto hash = fingerprint(req);
  if (fleet) {
    hash += nlohmann::json::array({"fleet", fleet->fleet_session_id, fleet->leader_epoch,
      fleet->reference_version, fleet->registration_revision, fleet->reference_seq, fleet->ttl_ms,
      fleet->expires_at_unix_ms}).dump();
  }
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
  std::optional<Clock::time_point> deadline;
  if (fleet) {
    deadline = reference_deadline(*fleet);
    if (!deadline) {
      out.error_code = "REFERENCE_EXPIRED";
      return;
    }
  }
  if (recovery_required_) {
    out.error_code = "RECOVERY_REQUIRED";
    return;
  }
  if (!lease_matches(req)) {
    out.error_code = "LEASE_EXPIRED";
    return;
  }
  if (business_ && programs_->busy()) {
    out.error_code = "PROGRAM_BUSY";
    return;
  }
  if (journal_.requests.size() >= 4096 || journal_.tasks.size() >= 4096) {
    out.error_code = "QUOTA_EXCEEDED";
    return;
  }
  const bool through = req.operation == Request::NAVIGATE_THROUGH_POSES;
  const bool follow = req.operation == Request::FOLLOW_PATH;
  if (teleop_ || vision_) {
    out.error_code = "TASK_BUSY";
    return;
  }
  if (req.operation == Request::NAVIGATE_TO_POSE || through || follow) {
    const auto valid_pose = [](const auto & goal) {
        return std::isfinite(goal.x_m) && std::isfinite(goal.y_m) &&
               std::isfinite(goal.yaw_rad) && goal.yaw_rad >= -std::numbers::pi &&
               goal.yaw_rad < std::numbers::pi;
      };
    if (follow && !follow_) {
      out.error_code = "FEATURE_DISABLED";
      return;
    }
    if ((through && (req.goals.size() < 2 || req.goals.size() > 64)) ||
      (!through && !req.goals.empty()) ||
      (follow && (req.path.size() < 2 || req.path.size() > 256)) ||
      (!follow && !req.path.empty()) || !std::ranges::all_of(req.goals, valid_pose) ||
      !std::ranges::all_of(req.path, valid_pose) ||
      std::adjacent_find(req.path.begin(), req.path.end(), [](const auto & a, const auto & b) {
        const auto distance = std::hypot(a.x_m - b.x_m, a.y_m - b.y_m);
        return !std::isfinite(distance) || distance < 0.001;
      }) != req.path.end())
    {
      out.error_code = "INVALID_ARGUMENT";
      return;
    }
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
    if (const auto error = start_error(req.binding, through, follow)) {
      out.error_code = error;
      return;
    }
    Task next;
    next.vehicle_id = vehicle_id_;
    next.task_id = new_id();
    next.revision = 1;
    next.execution_epoch = 1;
    next.status = Task::ACCEPTED;
    next.continuous_follow = fleet != nullptr;
    if (fleet) {
      next.reference_seq = fleet->reference_seq;
    }
    next.binding = req.binding;
    next.x_m = req.x_m;
    next.y_m = req.y_m;
    next.yaw_rad = req.yaw_rad;
    next.goals = req.goals;
    next.path = req.path;
    next.updated_at = now();
    next.reason = "WAITING_FOR_NAV2";
    record_navigation_owner();
    journal_.latest_id = next.task_id;
    journal_.tasks.emplace(next.task_id, next);
    attempt_.emplace();
    attempt_->goal_owner = lease_->message;
    if (follow) {attempt_->route.owner = lease_->message;}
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
    } else if (req.operation == Request::RESET_CONTINUE) {
      if (!attempt_ || !arbiter_ || req.execution_epoch != selected.execution_epoch ||
        req.soft_generation != attempt_->soft_generation || req.binding != selected.binding ||
        arbiter_->message.continue_request_id != req.request_id || estop())
      {
        out.error_code = "ESTOP_CONTINUE_UNAVAILABLE";
        return;
      }
      if (const auto error = continue_error(selected)) {
        out.error_code = error;
        return;
      }
      auto & execution = *attempt_;
      const auto grant = allocate_epoch();
      if (!grant) {
        out.error_code = "AUTHORIZATION_EPOCH_EXHAUSTED";
        return;
      }
      highest_epoch_ = grant;
      execution.short_stop = false;
      execution.stop_result = 0;
      execution.zero_confirm_ns = 0;
      execution.grant = grant;
      execution.granted_at = Clock::now();
      execution.continue_generation = arbiter_->message.estop_generation;
      transition(Task::RUNNING, "ESTOP_CONTINUED", false);
    } else if (req.operation == Request::RESUME) {
      if (selected.continuous_follow != (fleet != nullptr)) {
        out.error_code = "FLEET_REFERENCE_REQUIRED";
        return;
      }
      if (fleet && (!fleet_reference_ || selected.binding != fleet->binding ||
        fleet->principal != fleet_reference_->last.principal ||
        fleet->lease_id != fleet_reference_->last.lease_id ||
        fleet->lease_epoch != fleet_reference_->last.lease_epoch ||
        fleet->fleet_session_id != fleet_reference_->last.fleet_session_id ||
        fleet->leader_epoch != fleet_reference_->last.leader_epoch ||
        fleet->reference_version != fleet_reference_->last.reference_version ||
        fleet->registration_revision != fleet_reference_->last.registration_revision ||
        fleet->reference_seq <= selected.reference_seq))
      {
        out.error_code = "STALE_CONTEXT";
        return;
      }
      if (const auto error = resume_error(selected)) {
        out.error_code = error;
        return;
      }
      attempt_.emplace();
      record_navigation_owner();
      attempt_->goal_owner = lease_->message;
      if (!selected.path.empty()) {attempt_->route.owner = lease_->message;}
      ++selected.execution_epoch;
      ++selected.revision;
      selected.status = Task::ACCEPTED;
      selected.reason = "WAITING_FOR_NAV2";
      selected.updated_at = now();
      selected.has_feedback = false;
      selected.remaining_poses = -1;
      selected.nav2_error_code = 0;
      selected.nav2_error_message.clear();
      if (fleet) {
        selected.reference_seq = fleet->reference_seq;
        selected.x_m = fleet->goal.x_m;
        selected.y_m = fleet->goal.y_m;
        selected.yaw_rad = fleet->goal.yaw_rad;
      }
    } else {
      out.error_code = "INVALID_ARGUMENT";
      return;
    }
    out.task = selected;
  }
  if (fleet) {
    fleet_reference_.emplace(FleetReference{*fleet, *deadline});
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
  if (req.operation == Request::RESET_CONTINUE) {
    authorize(attempt_->grant, Authorization::NAVIGATION, attempt_->continue_generation);
  }
  publish();
}
}
