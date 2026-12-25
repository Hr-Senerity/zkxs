#include "aether_vehicle_gateway/chassis.hpp"
#include "aether_vehicle_gateway/api.hpp"
#include "aether_vehicle_gateway/hardware.hpp"

#include <rcl_interfaces/msg/parameter_descriptor.hpp>

#include <aether_mola_grid/map_bundle.hpp>

#include <algorithm>
#include <charconv>
#include <cmath>
#include <cstdio>
#include <ctime>
#include <fstream>
#include <limits>
#include <numbers>
#include <stdexcept>
#include <thread>
#include <utility>
#include <openssl/crypto.h>
#include <aether_velocity_arbiter/msg/speed_authorization.hpp>

namespace aether_vehicle_gateway
{
namespace
{
using namespace std::chrono_literals;
using Wall = std::chrono::system_clock;

bool drive_identified(RosAdapter & ros, const RosAdapter::State & sample)
{
  if (!sample.drive || std::chrono::steady_clock::now() - sample.drive_received >= 250ms) {
    return false;
  }
  const auto age = ros.age_ms(sample.drive->stamp);
  return age && *age < 250 && chassis::identified(*sample.drive);
}

uint8_t drive_modes(RosAdapter & ros, const RosAdapter::State & sample)
{
  return drive_identified(ros, sample) ? chassis::available(*sample.drive) : 0;
}
using Binding = RosAdapter::Binding;
using Task = RosAdapter::Task;
constexpr auto lease_ttl = 3s;
constexpr int access_seconds = 900;
constexpr int refresh_seconds = 604800;
constexpr int request_window = 24 * 3600;
constexpr int unpair_receipt_window = 7 * 24 * 3600;
constexpr std::size_t unpair_receipt_limit = 4096;
constexpr std::size_t business_request_limit = 16384;
constexpr char prefix[] = "/api/v1";
constexpr char lease_path[] = "/control/leases";
constexpr char reset_path[] = "/safety/estop/reset";
constexpr char soft_estop_path[] = "/safety/estop/soft";
constexpr char program_path[] = "/programs/action";

std::int64_t seconds_now()
{
  return std::chrono::duration_cast<std::chrono::seconds>(Wall::now().time_since_epoch()).count();
}

std::string datetime(Wall::time_point value = Wall::now())
{
  const auto seconds = std::chrono::floor<std::chrono::seconds>(value);
  const auto frac = std::chrono::duration_cast<std::chrono::milliseconds>(value - seconds).count();
  const auto t = Wall::to_time_t(seconds);
  std::tm utc {};
  gmtime_r(&t, &utc);
  char base[32] {};
  std::strftime(base, sizeof(base), "%Y-%m-%dT%H:%M:%S", &utc);
  char result[40] {};
  std::snprintf(result, sizeof(result), "%s.%03dZ", base, static_cast<int>(frac));
  return result;
}

std::string datetime(const builtin_interfaces::msg::Time & value)
{
  return datetime(Wall::time_point{std::chrono::seconds(value.sec) +
    std::chrono::nanoseconds(value.nanosec)});
}

Json ros_time(const builtin_interfaces::msg::Time & value)
{
  return {{"sec", value.sec}, {"nanosec", value.nanosec}, {"clock", "ros"}};
}

std::string string(const Json & object, const char * key, std::size_t maximum = 64)
{
  auto result = object.at(key).get<std::string>();
  if (result.empty() || result.size() > maximum) {
    throw std::invalid_argument("Invalid string");
  }
  return result;
}

std::uint64_t decimal(std::string_view text)
{
  std::uint64_t value{};
  const auto result = std::from_chars(text.data(), text.data() + text.size(), value);
  if (result.ec != std::errc{} || result.ptr != text.end() ||
    (text.size() > 1 && text.front() == '0'))
  {
    throw std::invalid_argument("Invalid decimal string");
  }
  return value;
}

std::uint64_t number(const Json & object, const char * key)
{
  return decimal(string(object, key, 20));
}

bool identifier(std::string_view text)
{
  return !text.empty() && text.size() <= 64 && std::ranges::all_of(text, [](unsigned char c) {
      return (c >= '0' && c <= '9') || (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') ||
             c == '-' || c == '_' || c == '.';
    });
}

bool hex_char(char c)
{
  return (c >= '0' && c <= '9') || (c >= 'a' && c <= 'f') || (c >= 'A' && c <= 'F');
}

bool secret(std::string_view value, std::size_t size)
{
  return value.size() == size && std::ranges::all_of(value, hex_char);
}

std::string request_id(const Json & body)
{
  auto id = string(body, "request_id", 36);
  if (id.size() != 36) {
    throw std::invalid_argument("Expected a request UUID");
  }
  for (std::size_t index = 0; index < id.size(); ++index) {
    const auto separator = index == 8 || index == 13 || index == 18 || index == 23;
    auto & value = id[index];
    if (separator ? value != '-' : !hex_char(value)) {
      throw std::invalid_argument("Expected a request UUID");
    }
    if (value >= 'A' && value <= 'F') {
      value += 'a' - 'A';
    }
  }
  return id;
}

Json public_binding(const Binding & binding)
{
  if (!binding.coordinate_epoch) {
    return nullptr;
  }
  if (binding.kind == Binding::SAVED_MAP && !binding.map_id.empty() && !binding.version.empty() &&
    binding.localization_session_id.empty())
  {
    return binding_json(binding);
  }
  if (binding.kind == Binding::LOCALIZATION_SESSION && !binding.localization_session_id.empty() &&
    binding.map_id.empty() && binding.version.empty())
  {
    return binding_json(binding);
  }
  return nullptr;
}

Binding parse_binding(const Json & value)
{
  Binding result;
  if (string(value, "frame_id") != "map") {
    throw std::invalid_argument("Expected a map frame");
  }
  const auto kind = string(value, "kind");
  const bool has_epoch = value.contains("coordinate_epoch");
  if (has_epoch) {
    result.coordinate_epoch = number(value, "coordinate_epoch");
    if (!result.coordinate_epoch) {
      throw std::invalid_argument("Expected a positive coordinate epoch");
    }
  }
  if (kind == "saved_map" && value.size() == (has_epoch ? 5u : 4u)) {
    result.kind = Binding::SAVED_MAP;
    result.map_id = string(value, "map_id");
    result.version = string(value, "version");
  } else if (kind == "localization_session" && value.size() == (has_epoch ? 4u : 3u)) {
    result.kind = Binding::LOCALIZATION_SESSION;
    result.localization_session_id = string(value, "localization_session_id");
  } else {
    throw std::invalid_argument("Unsupported map binding");
  }
  return result;
}

const char * task_status(std::uint8_t value)
{
  switch (value) {
    case Task::ACCEPTED: return "ACCEPTED";
    case Task::RUNNING: return "RUNNING";
    case Task::CANCELING: return "CANCELING";
    case Task::WAIT_ESTOP: return "WAIT_ESTOP";
    case Task::SUCCEEDED: return "SUCCEEDED";
    case Task::CANCELED: return "CANCELED";
    case Task::FAILED: return "FAILED";
    case Task::BLOCKED: return "BLOCKED";
    default: return "UNKNOWN";
  }
}

bool terminal(const Task & task)
{
  return task.status == Task::SUCCEEDED || task.status == Task::CANCELED ||
         task.status == Task::FAILED;
}

Json velocity_source(std::uint8_t source)
{
  using Speed = aether_velocity_arbiter::msg::SpeedAuthorization;
  switch (source) {
    case Speed::NONE: return "NONE";
    case Speed::NAVIGATION: return "NAVIGATION";
    case Speed::VISION: return "VISION";
    case Speed::TELEOP: return "TELEOP";
    default: return nullptr;
  }
}

double finite(const Json & object, const char * key)
{
  const auto value = object.at(key).get<double>();
  if (!std::isfinite(value)) {
    throw std::invalid_argument("Non-finite goal");
  }
  return value == 0 ? 0. : value;
}

Json goal_json(double x, double y, double yaw)
{
  return {{"x_m", x}, {"y_m", y}, {"yaw_rad", yaw}};
}

bool normalize_goal(Json & goal)
{
  if (!goal.is_object() || goal.size() != 3) {
    return false;
  }
  const auto yaw = finite(goal, "yaw_rad");
  if (yaw < -std::numbers::pi || yaw >= std::numbers::pi) {
    return false;
  }
  goal = goal_json(finite(goal, "x_m"), finite(goal, "y_m"), yaw);
  return true;
}

Json vision_json(const RosAdapter::VisionView * view)
{
  return {{"available_vision_ids", view && view->available ? Json(view->available_vision_ids) : Json::array()},
    {"current_vision_id", view && view->current_vision_id ? Json(view->current_vision_id) : Json(nullptr)},
    {"target_vision_id", view && view->target_vision_id ? Json(view->target_vision_id) : Json(nullptr)},
    {"phase", view ? view->phase : "UNAVAILABLE"},
    {"input_error_code", view && view->available && view->phase == "RUNNING" &&
      view->current_vision_id && view->current_vision_id == view->target_vision_id &&
      view->input_error_code == "INPUT_TIMEOUT" ? Json("INPUT_TIMEOUT") : Json(nullptr)},
    {"request_id", view && !view->request_id.empty() ? Json(view->request_id) : Json(nullptr)},
    {"result", view ? view->result : "NONE"},
    {"error_code", view && !view->error_code.empty() ? Json(view->error_code) : Json(nullptr)}};
}

Json program_json(const RosAdapter::Program * program)
{
  Json result = {{"revision", "0"}, {"state", "UNKNOWN"}, {"job", nullptr}};
  if (program) {
    result["revision"] = std::to_string(program->revision);
    result["state"] = program->state;
    if (!program->request_id.empty()) {
      result["job"] = {{"request_id", program->request_id}, {"action", program->action},
        {"status", program->status},
        {"error_code", program->error_code.empty() ? Json(nullptr) : Json(program->error_code)}};
    }
  }
  return result;
}

Json task_json(const Task & task, bool resume_allowed = false,
  std::string_view resume_block_reason = "TASK_NOT_WAITING_ESTOP")
{
  const auto status = task_status(task.status);
  Json error = nullptr, feedback = nullptr, result = nullptr;
  if (task.status == Task::FAILED || task.status == Task::BLOCKED || task.reason == "STOP_UNCONFIRMED" ||
    task.reason == "RECOVERY_REQUIRED")
  {
    error = {{"code", task.reason}, {"message", task.reason}, {"retryable", task.status == Task::BLOCKED && task.reason != "RECOVERY_REQUIRED"}};
    if (task.nav2_error_code || !task.nav2_error_message.empty()) {
      error["details"] = {{"nav2_error_code", task.nav2_error_code},
        {"nav2_error_message", task.nav2_error_message}};
    }
  }
  if (task.has_feedback) {
    feedback = {{"distance_remaining_m", task.distance_remaining_m}, {"eta_s", task.eta_s},
      {"recoveries", task.recoveries}, {"sampled_at", datetime(task.feedback_at)}};
    if (!task.goals.empty() && task.remaining_poses >= 0) {
      feedback["remaining_poses"] = task.remaining_poses;
    }
    if (!task.path.empty()) {
      feedback["speed_mps"] = task.controller_speed_mps;
      feedback.erase("eta_s");
      feedback.erase("recoveries");
    }
  }
  if (terminal(task)) {
    result = {{"finished_at", datetime(task.updated_at)}, {"status", status}, {"error", error}};
  }
  Json value = {{"task_id", task.task_id}, {"revision", std::to_string(task.revision)}, {"status", status},
    {"type", task.continuous_follow ? "continuous_follow" :
        !task.path.empty() ? "follow_path" : task.goals.empty() ? "navigate_to_pose" : "navigate_through_poses"},
    {"execution_epoch", std::to_string(task.execution_epoch)},
    {"binding", public_binding(task.binding)}, {"updated_at", datetime(task.updated_at)},
    {"feedback", feedback}, {"result", result}, {"error", error}, {"reason", task.reason},
    {"resume_allowed", resume_allowed},
    {"resume_block_reason", resume_allowed ? Json(nullptr) : Json(resume_block_reason)}};
  if (task.continuous_follow) {
    value["reference_seq"] = std::to_string(task.reference_seq);
  }
  if (!task.path.empty()) {
    auto path = Json::array();
    for (const auto & pose : task.path) {
      path.push_back(goal_json(pose.x_m, pose.y_m, pose.yaw_rad));
    }
    value["path"] = std::move(path);
  } else if (task.goals.empty()) {
    value["goal"] = goal_json(task.x_m, task.y_m, task.yaw_rad);
  } else {
    auto goals = Json::array();
    for (const auto & pose : task.goals) {
      goals.push_back(goal_json(pose.x_m, pose.y_m, pose.yaw_rad));
    }
    value["goals"] = std::move(goals);
  }
  return value;
}

std::string bearer(std::string_view field)
{
  if (field.starts_with("Bearer ") && secret(field.substr(7), 64)) {
    return sha256(field.substr(7));
  }
  return {};
}

std::string operation_id(std::string_view path, std::string_view base, std::string_view suffix)
{
  if (!path.starts_with(base) || !path.ends_with(suffix) ||
    path.size() <= base.size() + suffix.size())
  {
    throw std::invalid_argument("Invalid resource path");
  }
  const auto id = path.substr(base.size(), path.size() - base.size() - suffix.size());
  if (!identifier(id)) {
    throw std::invalid_argument("Invalid resource ID");
  }
  return std::string(id);
}


}

Api::Api(RosAdapter & ros, const std::filesystem::path & directory,
  std::string vehicle, std::string name, std::string fingerprint)
: vehicle_id(std::move(vehicle)), ros_(ros), store_(directory), maps_(ros), media_(ros), name_(std::move(name)),
  fingerprint_(std::move(fingerprint)),
  nx_snapshot_path_(ros.declare_parameter<std::string>("nx_snapshot_path", "")),
  fleet_session_(ros.declare_parameter<std::string>("fleet_session_id", "")),
  fleet_publisher_(ros.declare_parameter<std::string>("fleet_view_publisher", "")),
  fleet_readers_(ros.declare_parameter<std::vector<std::string>>("fleet_view_readers", std::vector<std::string>{})),
  epoch_(uuid())
{
  if (!identifier(vehicle_id) || name_.empty() || name_.size() > 64) {
    throw std::invalid_argument("Invalid gateway vehicle identity");
  }
  Transaction tx(store_);
  for (const auto & [key, value] : {std::pair{"vehicle_id", vehicle_id},
      std::pair{"fingerprint", fingerprint_}})
  {
    const auto saved = store_.one("SELECT value FROM config WHERE key=?", {key});
    if (saved && saved->front() != value) {
      throw std::runtime_error("Vehicle identity differs from the existing gateway database");
    }
    store_.execute("INSERT OR IGNORE INTO config VALUES (?,?)", {key, value});
  }
  control_revision_ = counter("control_revision") + 1;
  lease_epoch_ = counter("lease_epoch");
  safety_revision_ = counter("safety_revision");
  set_counter("control_revision", control_revision_);
  if (fleet_session_.empty() != fleet_publisher_.empty() ||
    (!fleet_session_.empty() && (!identifier(fleet_session_) || !identifier(fleet_publisher_))) ||
    !std::ranges::all_of(fleet_readers_, identifier)) {
    throw std::invalid_argument("Invalid fleet session or terminal configuration");
  }
  if (const auto stored = store_.one("SELECT value FROM config WHERE key=?", {"fleet_view:" + fleet_session_})) {
    const auto floor = Json::parse(stored->front());
    fleet_leader_ = number(floor, "leader_epoch");
    fleet_revision_ = number(floor, "revision");
    fleet_digest_ = string(floor, "digest");
    fleet_control_terminal_ = floor.value("writer_terminal_id", fleet_publisher_);
  }
  tx.commit();
  state_ = {{"capabilities", {{"navigate_to_pose", true}, {"navigate_through_poses", true}, {"estop_reset", true},
      {"task_resume", true}, {"map_preview", maps_.enabled()},
      {"map_management", maps_.enabled()}, {"initial_pose", maps_.enabled()},
      {"map_bundle_transfer", maps_.transfer_enabled()}, {"teleop", false}, {"vision_control", false},
      {"chassis_type", ""}, {"control_modes", Json::array()},
      {"self_unpair", true},
      {"localization_mode_control", false}, {"follow_path", ros_.follow_path_enabled()},
      {"fleet_view", !fleet_session_.empty()}, {"fleet_continuous_follow", false},
      {"media_profiles", media_.profiles()}}},
    {"alerts", Json::array()}, {"active_task", nullptr}, {"control", control()}, {"vision", vision_json(nullptr)}};
  state_["capabilities"]["parameters"] = true;
  rcl_interfaces::msg::ParameterDescriptor descriptor;
  descriptor.read_only = true;
  add_hardware(state_, [&](const std::string & name) {
      return ros.declare_parameter<std::string>(name, "", descriptor);
    });
  parameters_ = std::make_unique<VehicleParameters>(ros_, media_);
  tick();
}

std::uint64_t Api::counter(const char * key)
{
  auto value = store_.one("SELECT value FROM config WHERE key=?", {key});
  return value ? decimal(value->front()) : 0;
}

void Api::set_counter(const char * key, std::uint64_t value)
{
  store_.execute("INSERT INTO config VALUES (?,?) ON CONFLICT(key) DO UPDATE SET value=excluded.value",
    {key, std::to_string(value)});
}

Reply Api::error(const std::string & code, const std::string & id, Json details)
{
  unsigned status = 409;
  if (code == "UNAUTHORIZED") {status = 401;}
  else if (code == "FORBIDDEN") {status = 403;}
  else if (code == "NOT_FOUND" || code == "MAP_VERSION_NOT_FOUND") {status = 404;}
  else if (code == "INVALID_ARGUMENT" || code == "MAP_BUNDLE_INVALID") {status = 422;}
  else if (code == "MAP_BUNDLE_TOO_LARGE") {status = 413;}
  else if (code == "MAP_BUNDLE_IO_FAILED") {status = 500;}
  else if (code == "QUOTA_EXCEEDED" || code == "WRITE_QUOTA_EXCEEDED" ||
    code == "UNPAIR_QUOTA_EXCEEDED" ||
    code == "RATE_LIMITED") {status = 429;}
  else if (code == "TIMEOUT") {status = 504;}
  else if (code == "NOT_READY" || code == "UPSTREAM_FAILED" || code == "STORAGE_FAILED" ||
    code == "PROGRAM_UNCONFIRMED" || code == "PAIRING_UNAVAILABLE" ||
    code == "RECOVERY_REQUIRED" || code == "RESET_UNCONFIRMED") {status = 503;}
  Json body = {{"vehicle_id", vehicle_id}, {"error", {{"code", code}, {"message", code},
      {"retryable", (status == 503 || status == 504) && code != "RECOVERY_REQUIRED" &&
        code != "RESET_UNCONFIRMED"}, {"details", std::move(details)}}}};
  if (!id.empty()) {
    body["request_id"] = id;
  }
  return {status, std::move(body)};
}

Reply Api::http(std::string_view method, const std::string & path,
  std::string_view authorization, std::string_view body, std::string_view etag)
{
  Json parsed = Json::object();
  try {
    if ((method == "GET" || method == "PUT") && bundle_route(path)) {
      return transfer_bundle(method, path, authorization, body);
    }
    constexpr std::string_view grids_prefix = "/api/v1/fleet/grids/";
    if (method == "PUT" && (path == "/api/v1/fleet/view" || path.starts_with(grids_prefix))) {
      if (auto denied = fleet_publish_access(authorization)) {
        return *denied;
      }
      if (body.size() > fleet_view_limit) {
        return error("INVALID_ARGUMENT");
      }
      const auto id = path.starts_with(grids_prefix) ? path.substr(grids_prefix.size()) : "";
      if (path.starts_with(grids_prefix) && !identifier(id)) {
        return error("INVALID_ARGUMENT");
      }
      return fleet_publish(authorization, Json::parse(body), id);
    }
    if (method == "POST") {
      parsed = Json::parse(body);
      if (!parsed.is_object()) {
        return error("INVALID_ARGUMENT");
      }
    }
    return dispatch(method, path, authorization, parsed, etag);
  } catch (const Json::exception &) {
    return error("INVALID_ARGUMENT");
  } catch (const std::invalid_argument &) {
    return error("INVALID_ARGUMENT");
  } catch (const std::exception &) {
    RCLCPP_ERROR(ros_.get_logger(), "Gateway request failed in a local dependency");
    return error("UPSTREAM_FAILED");
  }
}

bool Api::bundle_route(std::string_view target)
{
  return target.starts_with("/api/v1/maps/") && target.ends_with("/bundle");
}

std::optional<Reply> Api::bundle_access(std::string_view authorization, bool write)
{
  std::lock_guard lock(mutex_);
  const auto actor = authenticate(bearer(authorization));
  if (!actor) {
    return error("UNAUTHORIZED");
  }
  if (write && actor->role != "operator") {
    return error("FORBIDDEN");
  }
  if (!maps_.transfer_enabled()) {
    return error("FEATURE_DISABLED");
  }
  return std::nullopt;
}

Reply Api::bundle_http_error(const std::string & code) {return error(code);}

Reply Api::transfer_bundle(std::string_view method, std::string_view target,
  std::string_view authorization, std::string_view body)
{
  const bool write = method == "PUT";
  if (auto denied = bundle_access(authorization, write)) {
    return std::move(*denied);
  }
  target.remove_prefix(std::string_view("/api/v1/maps/").size());
  if (target.size() < std::string_view("/bundle").size()) {
    return error("INVALID_ARGUMENT");
  }
  target.remove_suffix(std::string_view("/bundle").size());
  const auto cut = target.find('/');
  if (cut == std::string_view::npos) {
    return error("INVALID_ARGUMENT");
  }
  const std::string map_id(target.substr(0, cut)), version(target.substr(cut + 1));
  using Failure = aether_mola_grid::BundleFailure;
  try {
    if (!write) {
      return {200, nullptr, {}, maps_.export_version(map_id, version)};
    }
    const bool created = maps_.import_version(map_id, version, body);
    return {created ? 201u : 200u, {{"vehicle_id",vehicle_id},{"map_id",map_id},{"version",version},
        {"status",created ? "IMPORTED" : "ALREADY_PRESENT"}}};
  } catch (const aether_mola_grid::BundleTransferError & failed) {
    switch (failed.reason) {
      case Failure::missing: return error("MAP_VERSION_NOT_FOUND");
      case Failure::invalid: return error("MAP_BUNDLE_INVALID");
      case Failure::too_large: return error("MAP_BUNDLE_TOO_LARGE");
      case Failure::conflict: return error("MAP_VERSION_CONFLICT");
      case Failure::io: return error("MAP_BUNDLE_IO_FAILED");
    }
  } catch (const std::system_error &) {
    return error("MAP_BUNDLE_IO_FAILED");
  }
  return error("MAP_BUNDLE_IO_FAILED");
}

Reply Api::dispatch(std::string_view method, const std::string & target,
  std::string_view authorization, const Json & body, std::string_view etag)
{
  if (!target.starts_with("/api/v1/") || target.size() > 256) {
    return error("NOT_FOUND");
  }
  const auto path = target.substr(sizeof(prefix) - 1);
  if (method == "GET" && path == "/pair/info") {
    std::lock_guard lock(mutex_);
    return Pairing::enabled(store_) ?
      Reply{200, {{"vehicle_id", vehicle_id}, {"scheme", "opaque-v1"}}} :
      error("PAIRING_UNAVAILABLE");
  }
  if (method == "POST" && (path == "/pair/start" || path == "/pair/finish")) {
    std::lock_guard lock(mutex_);
    return pair_code(body, path == "/pair/finish");
  }
  if (method == "POST" && path == "/pair") {
    return error("NOT_FOUND");
  }
  if (method == "POST" && path == "/session/refresh") {
    std::lock_guard lock(mutex_);
    return refresh(body);
  }
  const auto token = bearer(authorization);
  if (method == "POST" && path == "/session/unpair") {
    return self_unpair(body, token);
  }
  if (method == "POST") {
    return write(path, body, token);
  }
  std::optional<Actor> actor;
  {
    std::lock_guard lock(mutex_);
    actor = authenticate(token);
    if (!actor) {
      return error("UNAUTHORIZED");
    }
    if (method == "GET" && (path == "/fleet/view" || path == "/fleet/view?layers=refs" ||
      path.starts_with("/fleet/grids/") || path.starts_with("/fleet/reference/grid?"))) {
      if (!fleet_reader(actor->terminal)) {
        return error("FORBIDDEN");
      }
      if (path.starts_with("/fleet/grids/")) {
        return fleet_grid_read(path.substr(std::string_view("/fleet/grids/").size()), etag);
      }
      if (path.starts_with("/fleet/reference/grid?")) {
        return fleet_grid_read(path.substr(std::string_view("/fleet/reference/grid").size()),
          etag, true);
      }
      return fleet_read(etag, path.ends_with("?layers=refs"));
    }
    if (method == "GET" && path == "/state") {
      return {200, snapshot()};
    }
    if (method == "GET" && path == "/vision") {
      return {200, {{"vehicle_id", vehicle_id}, {"vision", state_.at("vision")}}};
    }
    if (method == "GET" && path.starts_with("/parameters?")) {
      return parameter_read(path, *actor);
    }
    if (method == "GET" && maps_.enabled() && path.starts_with("/jobs/")) {
      sync_job();
      const auto job_id = operation_id(path, "/jobs/", "");
      const auto value = store_.one("SELECT body,created FROM jobs WHERE id=?", {job_id});
      if (!value) {
        return error("NOT_FOUND");
      }
      auto job = Json::parse(value->front());
      if ((job["status"] == "ACCEPTED" || job["status"] == "RUNNING") &&
        seconds_now() - std::stoll(value->at(1)) >= 3 &&
        (last_job_.is_null() || last_job_["job_id"] != job_id || !maps_.ready()))
      {
        job["status"] = "FAILED";
        job["error"] = {{"code","INTERRUPTED"},{"message","Map coordinator no longer reports the job"},{"retryable",false}};
      }
      return {200,{{"vehicle_id",vehicle_id},{"job",std::move(job)}}};
    }
  }
  if (method == "GET" && (maps_.enabled() || maps_.transfer_enabled()) && path == "/maps") {
    return {200,{{"vehicle_id",vehicle_id},{"maps",maps_.list()}}};
  }
  if (method == "GET" && (maps_.enabled() || maps_.transfer_enabled()) &&
    path.starts_with("/maps/") && path.ends_with("/preview"))
  {
    // Same preview:read rule as install_session(). Never consume the live preview budget.
    if (!maps_.enabled() && media_.profiles().empty()) {return error("FORBIDDEN");}
    const auto cut = path.find('/', 6);
    if (cut == std::string::npos || cut + 1 >= path.size() - 8) {return error("INVALID_ARGUMENT");}
    const auto id = path.substr(6, cut - 6);
    const auto version = path.substr(cut + 1, path.size() - 8 - cut - 1);
    std::unique_lock single(archive_encoder_, std::try_to_lock);
    if (!single) {return error("QUOTA_EXCEEDED");}
    {
      std::lock_guard lock(mutex_);
      auto & last = budgets_[actor->principal].archive_request;
      const auto now = Clock::now();
      if (now - last < 250ms) {return error("QUOTA_EXCEEDED");}
      last = now;
    }
    auto preview = maps_.archived_preview(id, version);
    if (preview.is_null()) {return error("MAP_VERSION_NOT_FOUND");}
    preview["vehicle_id"] = vehicle_id;
    if (preview.dump().size() > 360000) {return error("MAP_BUNDLE_INVALID");}
    return {200, std::move(preview)};
  }
  if (method == "GET" && maps_.enabled() && path == "/map/preview") {
    return map_preview(*actor, etag);
  }
  if (method == "GET" && path.starts_with("/tasks/")) {
    return get_task(operation_id(path, "/tasks/", ""));
  }
  if (method == "GET" && path.starts_with("/programs/jobs/")) {
    RosAdapter::ProgramAction::Request request;
    request.vehicle_id = vehicle_id;
    request.principal = actor->principal;
    request.request_id = request_id({{"request_id", operation_id(path, "/programs/jobs/", "")}});
    request.query_only = true;
    const auto answer = ros_.program_action(request);
    if (!answer || !answer->accepted) {
      return error(answer ? answer->error_code : "NOT_READY", request.request_id);
    }
    return {200, {{"vehicle_id", vehicle_id}, {"program", program_json(&answer->program)}}};
  }
  return error("NOT_FOUND");
}

Reply Api::pair_code(const Json & body, bool finish)
{
  if (string(body, "vehicle_id") != vehicle_id) {
    return error("FORBIDDEN");
  }
  const auto terminal = string(body, "terminal_id");
  if (!identifier(terminal) || string(body, "scheme") != "opaque-v1") {
    return error("INVALID_ARGUMENT");
  }
  if (!finish) {
    auto response = pairing_.start(store_, vehicle_id, terminal, fingerprint_, string(body, "ke1", 1024));
    if (!response.error.empty()) {
      return error(response.error);
    }
    return {200, {{"vehicle_id", vehicle_id}, {"scheme", "opaque-v1"},
        {"exchange_id", std::move(response.exchange_id)}, {"ke2", std::move(response.ke2)},
        {"tls_fingerprint", fingerprint_}, {"expires_in_s", 30}}};
  }

  Transaction tx(store_);
  if (!pairing_.finish(store_, vehicle_id, terminal, body.value("exchange_id", std::string{}),
      body.value("ke3", std::string{})))
  {
    return error("UNAUTHORIZED");
  }
  if (store_.one("SELECT 1 FROM pairings WHERE terminal=?", {terminal})) {
    return error("ALREADY_PAIRED");
  }
  if (store_.one("SELECT count(*) FROM pairings")->front() == "64") {
    return error("QUOTA_EXCEEDED");
  }
  const Actor actor{uuid(), terminal, "observer", true};
  store_.execute("INSERT INTO pairings (principal,terminal,role,estop_reset,code_pair) VALUES (?,?,?,0,1)",
    {actor.principal, actor.terminal, actor.role});
  auto reply = install_session(actor);
  tx.commit();
  return reply;
}

Reply Api::self_unpair(const Json & body, const std::string & token)
{
  if (body.size() != 3 || !body.contains("vehicle_id") || !body.contains("request_id") ||
    !body.contains("receipt_key"))
  {
    return error("INVALID_ARGUMENT");
  }
  if (string(body, "vehicle_id") != vehicle_id) {
    return error("FORBIDDEN");
  }
  const auto id = request_id(body);
  const auto key = string(body, "receipt_key");
  if (key.size() != 64 || !std::ranges::all_of(key, [](const char c) {
        return (c >= '0' && c <= '9') || (c >= 'a' && c <= 'f');
      }))
  {
    return error("INVALID_ARGUMENT", id);
  }
  const auto digest = sha256("self-unpair:" + key);
  const auto success = [&](const std::string & terminal) -> Reply {
      return {200, {{"vehicle_id", vehicle_id}, {"terminal_id", terminal},
          {"request_id", id}, {"status", "UNPAIRED"}}};
    };

  std::lock_guard serial(writes_);
  std::lock_guard lock(mutex_);
  const auto now = seconds_now();
  const auto prior = store_.one("SELECT proof_digest,terminal,expires FROM unpair_receipts WHERE id=?", {id});
  if (prior) {
    const auto & saved = prior->at(0);
    if (decimal(prior->at(2)) > static_cast<std::uint64_t>(now) && saved.size() == digest.size() &&
      CRYPTO_memcmp(saved.data(), digest.data(), digest.size()) == 0)
    {
      return success(prior->at(1));
    }
    // An existing receipt UUID is never another authenticated revocation.
    return error("UNAUTHORIZED", id);
  }
  const auto actor = authenticate(token);
  if (!actor) {
    return error("UNAUTHORIZED", id);
  }
  if (actor->role != "observer" && actor->role != "operator") {
    return error("FORBIDDEN", id);
  }
  if (fault_) {
    return error("STORAGE_FAILED", id);
  }
  const bool release = lease_ && lease_->holder.principal == actor->principal;
  const auto reply = success(actor->terminal);
  Transaction tx(store_);
  store_.execute("DELETE FROM unpair_receipts WHERE expires<=?", {std::to_string(now)});
  if (decimal(store_.one("SELECT count(*) FROM unpair_receipts")->front()) >= unpair_receipt_limit) {
    return error("UNPAIR_QUOTA_EXCEEDED", id);
  }
  store_.execute("INSERT INTO unpair_receipts (id,proof_digest,terminal,expires) VALUES (?,?,?,?)",
    {id, digest, actor->terminal, std::to_string(now + unpair_receipt_window)});
  store_.execute("DELETE FROM pairings WHERE principal=?", {actor->principal});
  if (release) {
    set_counter("control_revision", control_revision_ + 1);
  }
  tx.commit();
  ++unpair_generation_;
  if (release) {
    ++control_revision_;
    lease_.reset();
    publish_lease();
    delta({{"control", control()}});
  }
  return reply;
}

Reply Api::refresh(const Json & body)
{
  if (string(body, "vehicle_id") != vehicle_id) {
    return error("FORBIDDEN");
  }
  const auto refresh = string(body, "refresh_token");
  if (!secret(refresh, 64)) {
    return error("UNAUTHORIZED");
  }
  Transaction tx(store_);
  const auto row = store_.one("SELECT p.principal,p.terminal,p.role,p.code_pair FROM pairings p "
    "JOIN sessions s ON p.principal=s.principal WHERE s.refresh=? AND s.refresh_until>?",
    {sha256(refresh), std::to_string(seconds_now())});
  if (!row) {
    return error("UNAUTHORIZED");
  }
  auto reply = install_session({(*row)[0], (*row)[1], (*row)[2], (*row)[3] == "1"});
  tx.commit();
  return reply;
}

Reply Api::install_session(const Actor & actor)
{
  const auto access = random_hex(32);
  const auto refresh = random_hex(32);
  const auto now = seconds_now();
  store_.execute("INSERT INTO sessions VALUES (?,?,?,?,?) ON CONFLICT(principal) "
    "DO UPDATE SET access=excluded.access,refresh=excluded.refresh,"
    "access_until=excluded.access_until,refresh_until=excluded.refresh_until",
    {actor.principal, sha256(access), sha256(refresh), std::to_string(now + access_seconds),
      std::to_string(now + refresh_seconds)});
  return {200, {{"vehicle_id", vehicle_id}, {"terminal_id", actor.terminal}, {"role", actor.role},
      {"permissions", session_permissions(actor)}, {"tls_fingerprint", fingerprint_}, {"access_token", access},
      {"refresh_token", refresh}, {"expires_in_s", access_seconds},
      {"refresh_expires_in_s", refresh_seconds}}};
}

Json Api::session_permissions(const Actor & actor) const
{
  auto permissions = Json::array({"state:read"});
  if (fleet_reader(actor.terminal)) {
    permissions.push_back("fleet:view:read");
  }
  if (fleet_writer(actor)) {
    permissions.push_back("fleet:view:publish");
  }
  if (maps_.enabled() || !state_.at("capabilities").at("media_profiles").empty()) {
    permissions.push_back("preview:read");
  }
  if (actor.role == "operator") {
    permissions.push_back("task:write");
    permissions.push_back("program:write");
  }
  return permissions;
}

std::optional<Api::Actor> Api::authenticate(const std::string & token_hash)
{
  if (token_hash.empty()) {
    return std::nullopt;
  }
  const auto found = store_.one("SELECT p.principal,p.terminal,p.role,p.code_pair FROM pairings p "
    "JOIN sessions s ON p.principal=s.principal WHERE s.access=? AND s.access_until>?",
    {token_hash, std::to_string(seconds_now())});
  if (!found) {
    return std::nullopt;
  }
  return Actor{(*found)[0], (*found)[1], (*found)[2], (*found)[3] == "1"};
}

Reply Api::write(const std::string & path, const Json & body, const std::string & token)
{
  std::lock_guard serial(writes_);
  std::unique_lock lock(mutex_);
  const auto actor = authenticate(token);
  if (!actor) {
    return error("UNAUTHORIZED");
  }
  if (actor->role != "operator" || string(body, "vehicle_id") != vehicle_id) {
    return error("FORBIDDEN");
  }
  const auto id = request_id(body);
  if (path == "/parameters") {
    return parameter_write(body, *actor, id);
  }
  const bool fleet_follow = (path == "/tasks" && body.value("type","") == "continuous_follow") ||
    (path.starts_with("/tasks/") && (path.ends_with("/reference") ||
    (path.ends_with("/resume") && body.contains("fleet_context"))));
  const bool is_renew = path.starts_with("/control/leases/") && path.ends_with("/renew");
  const bool is_release = path.starts_with("/control/leases/") && path.ends_with("/release");
  const bool is_lease = path == lease_path || is_renew || is_release;
  const bool is_task = path == "/tasks" ||
    (path.starts_with("/tasks/") && (path.ends_with("/cancel") || path.ends_with("/resume")));
  const bool is_soft = path == soft_estop_path;
  const bool is_program = path == program_path;
  const bool is_vision = path == "/vision";
  const bool is_reset = path == reset_path;
  const bool is_teleop = path == "/teleop/start" || path == "/teleop/stop" || path == "/teleop/command";
  const bool is_map = maps_.enabled() &&
    (path == "/maps/load" || path == "/maps/save" || path == "/localization/initial_pose" ||
    path == "/localization/mode");
  if (!is_lease && !is_task && !is_reset && !is_soft && !is_map && !is_teleop && !fleet_follow &&
    !is_program && !is_vision)
  {
    return error("NOT_FOUND", id);
  }
  if (is_soft && (!body.contains("active") || !body["active"].is_boolean())) {
    return error("INVALID_ARGUMENT", id);
  }
  if (path == "/teleop/command") {
    expire();
    return teleop_write(lock, path, body, *actor, id, number(body, "expected_revision"));
  }
  auto normalized = body;
  normalized["request_id"] = id;
  if (fleet_follow) {
    if (!ros_.fleet_follow_ready()) {
      return error("FEATURE_DISABLED",id);
    }
    if (body.contains("goals") || body.contains("path") || !normalize_goal(normalized.at("goal"))) {
      return error("INVALID_ARGUMENT",id);
    }
    if (path.ends_with("/reference")) {
      read_binding(ros_.sample());
      expire();
      return fleet_follow_write(lock,path,normalized,*actor,id,{},std::nullopt);
    }
  } else if (path == "/tasks") {
    const auto type = string(body, "type");
    if (type == "navigate_to_pose" && !body.contains("goals") && !body.contains("path")) {
      if (!normalize_goal(normalized.at("goal"))) {
        return error("INVALID_ARGUMENT", id);
      }
    } else if ((type == "navigate_through_poses" && !body.contains("goal") && !body.contains("path")) ||
      (type == "follow_path" && !body.contains("goal") && !body.contains("goals")))
    {
      const bool follow = type == "follow_path";
      if (follow && !ros_.follow_path_enabled()) {
        return error("FEATURE_DISABLED", id);
      }
      auto & goals = normalized.at(follow ? "path" : "goals");
      if (!goals.is_array() || goals.size() < 2 || goals.size() > (follow ? 256u : 64u) ||
        !std::ranges::all_of(goals, normalize_goal))
      {
        return error("INVALID_ARGUMENT", id);
      }
    } else {
      return error("INVALID_ARGUMENT", id);
    }
  }
  const auto digest = sha256(Json::array({"POST", path, normalized}).dump());
  if (is_renew) {
    if (fault_) {
      return error("STORAGE_FAILED", id);
    }
    read_binding(ros_.sample());
    expire();
    return renew_lease(path, body, *actor, id, digest, number(body, "expected_revision"));
  }
  store_.execute("DELETE FROM requests WHERE created<=?", {std::to_string(seconds_now() - request_window)});
  const auto prior = store_.one("SELECT digest,intent,status,response FROM requests WHERE principal=? AND id=?",
    {actor->principal, id});
  if (prior) {
    if (prior->at(0) != digest) {
      return error("ID_CONFLICT", id);
    }
    if (prior->at(2) != "0") {
      auto response = Json::parse(prior->at(3));
      if (response.contains("task") && !response["task"].contains("resume_allowed")) {
        response["task"]["resume_allowed"] = false;
        response["task"]["resume_block_reason"] = "TASK_NOT_WAITING_ESTOP";
      }
      return {static_cast<unsigned>(decimal(prior->at(2))), std::move(response)};
    }
  } else if (!is_release && business_quota_full()) {
    return error("WRITE_QUOTA_EXCEEDED", id);
  }
  if (fault_) {
    return error("STORAGE_FAILED", id);
  }
  const auto expected = number(body, "expected_revision");
  read_binding(ros_.sample());
  expire();
  if (is_lease) {
    return lease_write(path, body, *actor, id, digest, expected);
  }
  if (fleet_follow) {
    return fleet_follow_write(lock,path,normalized,*actor,id,digest,prior);
  }
  if (is_reset || is_soft) {
    return reset_write(lock, body, *actor, id, digest, expected, prior, is_soft);
  }
  if (is_program) {
    return program_write(lock, body, *actor, id, digest, expected, prior);
  }
  if (is_map) {
    return map_write(lock, path, body, *actor, id, digest, expected, prior);
  }
  if (is_teleop) {
    return teleop_write(lock, path, body, *actor, id, expected, digest, prior);
  }
  if (is_vision) {
    return vision_write(lock, body, *actor, id, expected, digest, prior);
  }
  return task_write(lock, path, normalized, *actor, id, digest, expected, prior);
}

Reply Api::parameter_read(const std::string & path, const Actor & actor)
{
  constexpr std::string_view group_key = "/parameters?group=";
  constexpr std::string_view request_key = "/parameters?request_id=";
  if (path.starts_with(group_key)) {
    const auto group = path.substr(group_key.size());
    auto view = parameters_->view(group);
    if (!view) {
      return error("INVALID_ARGUMENT");
    }
    (*view)["vehicle_id"] = vehicle_id;
    (*view)["group"] = group;
    return {200, std::move(*view)};
  }
  if (!path.starts_with(request_key)) {
    return error("INVALID_ARGUMENT");
  }
  const auto id = request_id({{"request_id", path.substr(request_key.size())}});
  const auto row = store_.one(
    "SELECT response FROM requests WHERE principal=? AND id=? AND intent='parameters' AND created>?",
    {actor.principal, id, std::to_string(seconds_now() - request_window)});
  if (!row) {
    return error("NOT_FOUND", id);
  }
  auto result = Json::parse(row->front());
  if (!parameter_operations_.contains({actor.principal, id}) && result["status"] == "ACCEPTED") {
    result["status"] = "UNCERTAIN";
    result["error"] = {{"code", "INTERRUPTED"}, {"message", "Gateway restarted before confirmation"}};
  }
  return {200, std::move(result)};
}

Reply Api::parameter_write(const Json & body, const Actor & actor, const std::string & id)
{
  const auto digest = sha256(Json::array({"POST", "/parameters", body}).dump());
  store_.execute("DELETE FROM requests WHERE created<=?", {std::to_string(seconds_now() - request_window)});
  const auto prior = store_.one("SELECT digest,response FROM requests WHERE principal=? AND id=?",
    {actor.principal, id});
  if (prior) {
    if (prior->front() != digest) {
      return error("ID_CONFLICT", id);
    }
    auto reply = parameter_read("/parameters?request_id=" + id, actor);
    if (reply.status == 200 && reply.body["status"] == "ACCEPTED") {
      reply.status = 202;
    }
    return reply;
  }
  if (fault_) {
    return error("STORAGE_FAILED", id);
  }
  expire();
  if (!held(actor, body)) {
    return error("LEASE_EXPIRED", id);
  }
  if (business_quota_full()) {
    return error("WRITE_QUOTA_EXCEEDED", id);
  }
  const auto group = string(body, "group");
  const auto group_revision = std::to_string(number(body, "expected_group_revision"));
  Json accepted;
  const auto add_identity = [this, group, id](Json & result) {
      result["vehicle_id"] = vehicle_id;
      result["group"] = group;
      result["request_id"] = id;
    };
  const auto failure = parameters_->submit(
    group, {{"token", sha256(actor.principal + ':' + id)}},
    group_revision, body.at("values"),
    [this, actor, body] {
      const std::lock_guard lock(mutex_);
      const auto role = store_.one("SELECT role FROM pairings WHERE principal=?", {actor.principal});
      return !fault_ && role && role->front() == "operator" && held(actor, body);
    },
    [&](const Json & view) {
      accepted = view;
      add_identity(accepted);
      accepted["status"] = "ACCEPTED";
      accepted["error"] = nullptr;
      parameter_operations_.emplace(actor.principal, id);
      try {
        store_.execute("INSERT INTO requests VALUES (?,?,?,'parameters',202,?,?)",
          {actor.principal, id, digest, accepted.dump(), std::to_string(seconds_now())});
      } catch (...) {
        parameter_operations_.erase({actor.principal, id});
        throw;
      }
    },
    [this, actor, id, add_identity](Json result) {
      const std::lock_guard lock(mutex_);
      try {
        add_identity(result);
        store_.execute("UPDATE requests SET status=200,response=? WHERE principal=? AND id=?",
          {result.dump(), actor.principal, id});
      } catch (const std::exception &) {
        RCLCPP_ERROR(ros_.get_logger(), "Could not persist the parameter result");
      }
      parameter_operations_.erase({actor.principal, id});
    });
  return failure.empty() ? Reply{202, std::move(accepted)} : error(failure, id);
}

Reply Api::program_write(std::unique_lock<std::mutex> & lock, const Json & body, const Actor & actor,
  const std::string & id, const std::string & digest, std::uint64_t expected,
  const std::optional<Store::Row> & prior)
{
  const auto action = string(body, "action");
  if (action != "start" && action != "stop" && action != "restart") {
    return error("INVALID_ARGUMENT", id);
  }
  if (!prior && !held(actor, body)) {
    return error("LEASE_EXPIRED", id);
  }
  if (!ros_.program_ready()) {
    return error("NOT_READY", id);
  }
  RosAdapter::ProgramAction::Request request;
  request.vehicle_id = vehicle_id;
  request.principal = actor.principal;
  request.request_id = id;
  request.expected_revision = expected;
  request.lease_id = string(body, "lease_id");
  request.lease_epoch = number(body, "lease_epoch");
  request.action = action;
  if (body.contains("mapping_disposition")) {
    request.mapping_disposition = string(body, "mapping_disposition");
    if (action == "start" || (request.mapping_disposition != "saved" &&
      request.mapping_disposition != "discard"))
    {
      return error("INVALID_ARGUMENT", id);
    }
  }
  // An interrupted write can be looked up but is never dispatched a second time.
  request.lookup_only = prior.has_value();
  if (!prior) {
    store_.execute("INSERT INTO requests VALUES (?,?,?,'program',0,'',?)",
      {actor.principal, id, digest, std::to_string(seconds_now())});
  }
  lock.unlock();
  auto answer = ros_.program_action(request);
  // The executor may receive the Service call before the control-lease heartbeat.
  for (int attempt = 0; attempt < 5 && !prior && answer &&
    answer->error_code == "LEASE_EXPIRED"; ++attempt)
  {
    std::this_thread::sleep_for(40ms);
    lock.lock();
    expire();
    const bool still_held = held(actor, body);
    lock.unlock();
    if (!still_held) {
      break;
    }
    answer = ros_.program_action(request);
  }
  lock.lock();
  if (!answer) {
    return error("PROGRAM_UNCONFIRMED", id);
  }
  if (!answer->accepted) {
    if (!prior) {
      store_.execute("DELETE FROM requests WHERE principal=? AND id=?", {actor.principal, id});
    }
    return error(answer->error_code, id);
  }
  Reply response{202, {{"vehicle_id", vehicle_id}, {"program", program_json(&answer->program)}}};
  store_.execute("UPDATE requests SET status='202', response=? WHERE principal=? AND id=?",
    {response.body.dump(), actor.principal, id});
  return response;
}

Reply Api::teleop_write(std::unique_lock<std::mutex> & lock, const std::string & path,
  const Json & body, const Actor & actor, const std::string & id, std::uint64_t expected,
  const std::string & digest, const std::optional<Store::Row> & prior)
{
  if (!ros_.teleop_ready()) {
    return error("FEATURE_DISABLED", id);
  }
  if (fault_) {
    return error("STORAGE_FAILED", id);
  }
  if (!held(actor, body)) {
    return error("LEASE_EXPIRED", id);
  }
  if (expected != control_revision_) {
    return error("STALE_REVISION", id);
  }
  using Request = RosAdapter::Teleop::Request;
  Request request;
  const bool start = path == "/teleop/start", command = path == "/teleop/command";
  request.operation = start ? Request::START : command ? Request::COMMAND : Request::STOP;
  request.lookup_only = start && prior.has_value();
  request.vehicle_id = vehicle_id;
  request.principal = actor.principal;
  request.lease_id = lease_->id;
  request.lease_epoch = lease_epoch_;
  request.expected_revision = expected;
  request.teleop_id = start ? id : string(body, "teleop_id");
  std::optional<Joystick> selected;
  if (!start && body.contains("control_mode")) {
    return error("INVALID_ARGUMENT", id);
  }
  if (start || command) {
    const auto sample = ros_.sample();
    const auto modes = drive_modes(ros_, sample);
    if (!modes) {
      joystick_.reset();
      return error("NOT_READY", id);
    }
    const auto & drive = *sample.drive;
    request.driver_instance = drive.driver_instance;
    if (start) {
      if (!body.contains("control_mode") || !body.at("control_mode").is_string()) {
        return error("INVALID_ARGUMENT", id);
      }
      const auto mode = chassis::mode_id(string(body, "control_mode"));
      if (!(modes & chassis::bit(mode))) {return error("INVALID_ARGUMENT", id);}
      selected = Joystick{id, drive.chassis_type, drive.driver_instance, lease_epoch_, mode, modes};
    } else if (!joystick_ || joystick_->id != request.teleop_id ||
      joystick_->lease_epoch != lease_epoch_ || joystick_->driver != drive.driver_instance ||
      joystick_->modes != modes || joystick_->chassis_type != drive.chassis_type)
    {
      return error("TELEOP_INACTIVE", id);
    }
  }
  if (command) {
    request.sequence = number(body, "sequence");
    for (const auto * key : {"linear_x_mps", "linear_y_mps", "angular_z_radps"}) {
      if (!body.contains(key) || !body.at(key).is_number()) {return error("INVALID_ARGUMENT", id);}
    }
    request.linear_y_mps = body.at("linear_y_mps").get<double>();
    request.linear_x_mps = body.at("linear_x_mps").get<double>();
    request.angular_z_radps = body.at("angular_z_radps").get<double>();
    if (!std::isfinite(request.linear_x_mps) || !std::isfinite(request.linear_y_mps) ||
      !std::isfinite(request.angular_z_radps))
    {
      return error("INVALID_ARGUMENT", id);
    }
  } else if (!prior) {
    store_.execute("INSERT INTO requests VALUES (?,?,?,'teleop',0,'',?)",
      {actor.principal, id, digest, std::to_string(seconds_now())});
  }
  lock.unlock();
  const auto outcome = ros_.teleop(request);
  lock.lock();
  if (!outcome) {
    return error("TIMEOUT", id);
  }
  if (!outcome->error_code.empty()) {
    if (!command && !prior) {
      store_.execute("DELETE FROM requests WHERE principal=? AND id=?", {actor.principal,id});
    }
    return error(outcome->error_code, id);
  }
  Reply reply{start ? 201u : 200u, {{"vehicle_id",vehicle_id},{"teleop_id",request.teleop_id}}};
  if (command) {
    reply.body["sequence"] = std::to_string(request.sequence);
  } else {
    if (start) {
      // Task admission ran without the API mutex. Do not signal a stale mode
      // if the SDK restarted or its capability snapshot expired meanwhile.
      const auto latest = ros_.sample();
      if (!held(actor, body) || expected != control_revision_ ||
        drive_modes(ros_, latest) != selected->modes ||
        latest.drive->driver_instance != selected->driver ||
        latest.drive->chassis_type != selected->chassis_type)
      {
        return error("TELEOP_INACTIVE", id);
      }
      joystick_ = selected;
      ros_.publish_control_mode(selected->mode);
      reply.body["ttl_ms"] = 200;
    } else if (joystick_ && joystick_->id == request.teleop_id) {
      joystick_.reset();
    }
    store_.execute("UPDATE requests SET status=?,response=? WHERE principal=? AND id=?",
      {std::to_string(reply.status),reply.body.dump(),actor.principal,id});
  }
  return reply;
}

Reply Api::vision_write(std::unique_lock<std::mutex> & lock, const Json & body,
  const Actor & actor, const std::string & id, std::uint64_t expected,
  const std::string & digest, const std::optional<Store::Row> & prior)
{
  const auto & feature = body.at("vision_id");
  const auto & active = body.at("active");
  if (!feature.is_number_integer() || !active.is_boolean() ||
    (feature.is_number_unsigned() ? feature.get<uint64_t>() == 0 :
    feature.get<int64_t>() <= 0) || feature.get<uint64_t>() > std::numeric_limits<int32_t>::max())
  {
    return error("INVALID_ARGUMENT", id);
  }
  if (!ros_.vision_ready()) {
    return error("FEATURE_DISABLED", id);
  }
  if (!held(actor, body)) {
    return error("LEASE_EXPIRED", id);
  }
  if (expected != control_revision_) {
    return error("STALE_REVISION", id);
  }
  RosAdapter::SetVision::Request request;
  request.request_id = id;
  request.vehicle_id = vehicle_id;
  request.principal = actor.principal;
  request.lease_id = lease_->id;
  request.lease_epoch = lease_epoch_;
  request.expected_revision = expected;
  request.vision_id = feature.get<uint32_t>();
  request.active = active.get<bool>();
  request.lookup_only = prior.has_value();
  if (!prior) {
    store_.execute("INSERT INTO requests VALUES (?,?,?,'vision',0,'',?)",
      {actor.principal, id, digest, std::to_string(seconds_now())});
  }
  lock.unlock();
  const auto outcome = ros_.set_vision(request);
  lock.lock();
  if (!outcome) {
    return error("TIMEOUT", id);
  }
  if (!outcome->error_code.empty()) {
    if (!prior) {
      store_.execute("DELETE FROM requests WHERE principal=? AND id=?", {actor.principal,id});
    }
    return error(outcome->error_code, id);
  }
  Reply reply{202, {{"vehicle_id", vehicle_id}, {"request_id", id},
      {"vision_id", request.vision_id}, {"active", request.active}, {"accepted", true},
      {"operation_id", outcome->operation_id}, {"result", outcome->result}}};
  store_.execute("UPDATE requests SET status=?,response=? WHERE principal=? AND id=?",
    {std::to_string(reply.status), reply.body.dump(), actor.principal,id});
  return reply;
}

bool Api::held(const Actor & actor, const Json & body) const
{
  return lease_ && lease_->expires > Clock::now() && lease_->holder.principal == actor.principal &&
         lease_->id == string(body, "lease_id") && lease_epoch_ == number(body, "lease_epoch");
}

Json Api::control() const
{
  return {{"revision", std::to_string(control_revision_)},
    {"holder_terminal_id", lease_ ? Json(lease_->holder.terminal) : Json(nullptr)},
    {"lease_epoch", std::to_string(lease_epoch_)},
    {"expires_at", lease_ ? Json(datetime(Wall::now() + (lease_->expires - Clock::now()))) : Json(nullptr)}};
}

Reply Api::lease_write(const std::string & path, const Json & body, const Actor & actor,
  const std::string & id, const std::string & digest, std::uint64_t expected)
{
  const bool acquire = path == lease_path;
  if (acquire && lease_) {
    return error("LEASE_BUSY", id, {{"control", control()}});
  }
  if (!acquire &&
    (operation_id(path, "/control/leases/", "/release") != string(body, "lease_id") || !held(actor, body)))
  {
    return error("LEASE_EXPIRED", id, {{"control", control()}});
  }
  if (expected != control_revision_) {
    return error("STALE_REVISION", id, {{"control", control()}});
  }
  const auto expires = Clock::now() + lease_ttl;
  const auto expiration = acquire ? Json(datetime(Wall::now() + lease_ttl)) : Json(nullptr);
  const auto revision = control_revision_ + 1;
  const auto epoch = lease_epoch_ + (acquire ? 1 : 0);
  const auto lease_id = acquire ? random_hex(16) : std::string{};
  Reply reply{acquire ? 201u : 200u, {{"vehicle_id", vehicle_id}}};
  if (!acquire) {
    reply.body["control"] = {{"revision", std::to_string(revision)}, {"holder_terminal_id", nullptr},
      {"lease_epoch", std::to_string(epoch)}, {"expires_at", nullptr}};
  } else {
    reply.body.update(Json{{"lease_id", lease_id}, {"lease_epoch", std::to_string(epoch)},
      {"control_revision", std::to_string(revision)}, {"expires_at", expiration}, {"ttl_ms", 3000},
      {"lease_renew_sequence", true}});
  }
  Transaction tx(store_);
  set_counter("control_revision", revision);
  set_counter("lease_epoch", epoch);
  store_.execute("INSERT INTO requests VALUES (?,?,?,?,?,?,?)",
    {actor.principal, id, digest, acquire ? "" : "lease_release",
    std::to_string(reply.status), reply.body.dump(), std::to_string(seconds_now())});
  tx.commit();
  control_revision_ = revision;
  lease_epoch_ = epoch;
  if (acquire) {
    lease_.emplace(Lease{actor, lease_id, expires, 0, {}});
  } else {
    lease_.reset();
  }
  publish_lease();
  auto update = control();
  update["expires_at"] = expiration;
  delta({{"control", update}});
  return reply;
}

Reply Api::renew_lease(const std::string & path, const Json & body, const Actor & actor,
  const std::string & id, const std::string & digest, std::uint64_t expected)
{
  if (operation_id(path, "/control/leases/", "/renew") != string(body, "lease_id") ||
    !held(actor, body))
  {
    return error("LEASE_EXPIRED", id, {{"control", control()}});
  }
  const auto sequence = number(body, "renew_seq");
  auto & lease = *lease_;
  if (sequence == 0) {
    return error("INVALID_ARGUMENT", id);
  }
  if (sequence < lease.renew_seq) {
    return error("LEASE_RENEW_STALE", id);
  }
  if (lease.renewal && (sequence == lease.renew_seq || id == lease.renewal->request_id)) {
    const auto & prior = *lease.renewal;
    return prior.request_id == id && prior.digest == digest ? prior.reply : error("ID_CONFLICT", id);
  }
  if (expected != control_revision_) {
    return error("STALE_REVISION", id, {{"control", control()}});
  }

  const auto expires = Clock::now() + lease_ttl;
  const auto expiration = datetime(Wall::now() + lease_ttl);
  Reply reply{200, {{"vehicle_id", vehicle_id}, {"lease_id", lease.id},
      {"lease_epoch", std::to_string(lease_epoch_)}, {"control_revision", std::to_string(control_revision_)},
      {"expires_at", expiration}, {"ttl_ms", 3000}}};
  reply.body["renew_seq"] = std::to_string(sequence);
  lease.renewal = LeaseReceipt{id, digest, reply};
  lease.renew_seq = sequence;
  lease.expires = expires;
  publish_lease();
  auto update = control();
  update["expires_at"] = expiration;
  delta({{"control", update}});
  RCLCPP_DEBUG(ros_.get_logger(), "Lease renewal accepted request_id=%s renew_seq=%s control_revision=%s",
    id.c_str(), reply.body.at("renew_seq").get_ref<const std::string &>().c_str(),
    reply.body.at("control_revision").get_ref<const std::string &>().c_str());
  return reply;
}

bool Api::business_quota_full()
{
  return decimal(store_.one("SELECT count(*) FROM requests WHERE intent<>'lease_release'")->front()) >=
         business_request_limit;
}

Reply Api::task_write(std::unique_lock<std::mutex> & lock, const std::string & path,
  const Json & body, const Actor & actor, const std::string & id, const std::string & digest,
  std::uint64_t expected, const std::optional<Store::Row> & prior)
{
  RosAdapter::Mutate::Request request;
  request.vehicle_id = vehicle_id;
  request.principal = actor.principal;
  request.request_id = id;
  request.expected_revision = expected;
  request.lease_id = string(body, "lease_id");
  request.lease_epoch = number(body, "lease_epoch");
  request.operation = RosAdapter::Mutate::Request::CANCEL;
  const bool submitting = path == "/tasks";
  const bool has_lease = held(actor, body);
  bool current_fleet = true;
  if (!prior && !has_lease) {
    return error("LEASE_EXPIRED", id);
  }
  if (submitting) {
    if (!prior && maps_.enabled() && maps_.busy()) {
      return error("NOT_READY", id);
    }
    const auto type = string(body, "type");
    const bool through = type == "navigate_through_poses", follow = type == "follow_path";
    request.operation = follow ? RosAdapter::Mutate::Request::FOLLOW_PATH :
      through ? RosAdapter::Mutate::Request::NAVIGATE_THROUGH_POSES :
      RosAdapter::Mutate::Request::NAVIGATE_TO_POSE;
    request.binding = parse_binding(body.at("binding"));
    if (body.contains("fleet_context")) {
      current_fleet = request.binding.coordinate_epoch &&
        fleet_context_matches(actor, body.at("fleet_context"), body.at("binding"));
      if (!prior && !current_fleet) {
        return error("STALE_FLEET_CONTEXT", id);
      }
    }
    if (!request.binding.coordinate_epoch) {
      request.binding.coordinate_epoch = prior ? decimal(prior->at(1)) :
        (binding_ ? binding_->coordinate_epoch : 0);
    }
    if (!prior && (!binding_ || request.binding != *binding_)) {
      return error("MAP_BINDING_MISMATCH", id, {{"current_binding", current_binding()}});
    }
    if (!prior && expected != control_revision_) {
      return error("STALE_REVISION", id, {{"control", control()}});
    }
    if (through || follow) {
      for (const auto & goal : body.at(follow ? "path" : "goals")) {
        aether_task_executor::msg::GoalPose pose;
        pose.x_m = finite(goal, "x_m");
        pose.y_m = finite(goal, "y_m");
        pose.yaw_rad = finite(goal, "yaw_rad");
        if (follow) {
          request.path.push_back(std::move(pose));
        } else {
          request.goals.push_back(std::move(pose));
        }
      }
    } else {
      const auto & goal = body.at("goal");
      request.x_m = finite(goal, "x_m");
      request.y_m = finite(goal, "y_m");
      request.yaw_rad = finite(goal, "yaw_rad");
    }
  } else {
    const bool resume = path.ends_with("/resume");
    request.operation = resume ? RosAdapter::Mutate::Request::RESUME : RosAdapter::Mutate::Request::CANCEL;
    request.task_id = operation_id(path, "/tasks/", resume ? "/resume" : "/cancel");
  }
  if (!ros_.mutate_ready()) {
    return error("NOT_READY", id);
  }
  request.lookup_only = prior && (!has_lease || !current_fleet || (submitting &&
    (expected != control_revision_ || !binding_ || request.binding != *binding_)));
  if (!prior) {
    store_.execute("INSERT INTO requests VALUES (?,?,?,?,0,'',?)",
      {actor.principal, id, digest, std::to_string(request.binding.coordinate_epoch),
        std::to_string(seconds_now())});
  }
  lock.unlock();
  auto outcome = ros_.mutate(request);
  // The reliable lease Topic and Service use independent DDS readers.
  for (int attempt = 0; attempt < 5 && outcome && !request.lookup_only &&
    outcome->error_code == "LEASE_EXPIRED"; ++attempt)
  {
    std::this_thread::sleep_for(40ms);
    lock.lock();
    expire();
    const bool still_held = held(actor, body) && (!submitting || !body.contains("fleet_context") ||
      fleet_context_matches(actor, body.at("fleet_context"), body.at("binding"))) &&
      (!submitting || (expected == control_revision_ && binding_ && request.binding == *binding_));
    lock.unlock();
    if (!still_held) {
      break;
    }
    outcome = ros_.mutate(request);
  }
  lock.lock();
  if (!outcome) {
    return error("TIMEOUT", id);
  }
  if (!outcome->accepted) {
    auto code = outcome->error_code.empty() ? std::string("UPSTREAM_FAILED") : outcome->error_code;
    if (request.lookup_only && code == "NOT_FOUND") {
      code = !current_fleet ? "STALE_FLEET_CONTEXT" : has_lease ? "STALE_REVISION" : "LEASE_EXPIRED";
    }
    // Keep uncertain intents until the executor can prove their prior result.
    if (!prior || (code != "RECOVERY_REQUIRED" && code != "STORAGE_FAILED")) {
      store_.execute("DELETE FROM requests WHERE principal=? AND id=?", {actor.principal, id});
    }
    Json details = Json::object();
    if (code == "MAP_BINDING_MISMATCH") {
      details["current_binding"] = current_binding();
    }
    return error(code, id, details);
  }
  Reply reply{202, {{"vehicle_id", vehicle_id}, {"task", task_json(outcome->task)}}};
  store_.execute("UPDATE requests SET status=?, response=? WHERE principal=? AND id=?",
    {"202", reply.body.dump(), actor.principal, id});
  return reply;
}

Reply Api::get_task(const std::string & id)
{
  const auto answer = ros_.get(vehicle_id, id);
  if (!answer) {
    return error("NOT_READY");
  }
  if (!answer->found) {
    return error("NOT_FOUND");
  }
  return {200, {{"vehicle_id", vehicle_id},
      {"task", task_json(answer->task, answer->resume_allowed, answer->resume_block_reason)}}};
}

Reply Api::reset_write(std::unique_lock<std::mutex> & lock, const Json & body, const Actor & actor,
  const std::string & id, const std::string & digest, std::uint64_t expected,
  const std::optional<Store::Row> & prior, bool soft)
{
  const auto sample = ros_.sample();
  auto safety = update_safety(sample);
  if (!state_.contains("safety") || state_.at("safety") != safety) {
    delta({{"safety", safety}});
  }
  if (prior) {
    // An interrupted reset may have reached the arbiter. Retrying it could clear a new stop.
    return error("RESET_UNCONFIRMED", id, {{"safety", safety}});
  }
  if (!held(actor, body)) {
    return error("LEASE_EXPIRED", id);
  }
  if (expected != safety_revision_) {
    return error("STALE_REVISION", id, {{"safety", safety}});
  }
  if ((soft && (body.at("active") != true || body.contains("continue_task"))) ||
    (!soft && body.contains("clear_app_soft") && body.at("clear_app_soft") != true))
  {
    return error("INVALID_ARGUMENT", id);
  }
  const bool clear = !soft && body.contains("clear_app_soft");
  if (!soft && (!safety.at("drive_feedback_fresh").get<bool>() ||
    safety.at("chassis_estop_active").is_null()))
  {
    return error("DRIVE_FEEDBACK_STALE", id, {{"safety", safety}});
  }
  if (soft ? !ros_.soft_estop_ready() : !ros_.reset_ready()) {
    return error("NOT_READY", id);
  }
  if (!sample.arbiter || safety.at("app_soft_estop_active").is_null()) {
    return error("NOT_READY", id);
  }
  const auto generation = sample.arbiter->estop_generation;
  RosAdapter::Mutate::Request request;
  bool proceed = false;
  if (!soft && body.contains("continue_task")) {
    const auto & selected = body.at("continue_task");
    if (!clear || !selected.is_object() || selected.size() != 3) {return error("INVALID_ARGUMENT", id);}
    request.task_id = string(selected, "task_id");
    request.expected_revision = number(selected, "task_revision");
    request.execution_epoch = number(selected, "execution_epoch");
    if (!sample.task || sample.task->task.task_id != request.task_id ||
      sample.task->task.execution_epoch != request.execution_epoch ||
      sample.task->task.revision != request.expected_revision)
    {
      return error("STALE_REVISION", id, {{"safety", safety}});
    }
    proceed = safety.at("soft_continue_available") == true;
    request.vehicle_id = vehicle_id;
    request.request_id = id;
    request.principal = actor.principal;
    request.lease_id = lease_->id;
    request.lease_epoch = lease_epoch_;
    request.operation = RosAdapter::Mutate::Request::RESET_CONTINUE;
    request.soft_generation = generation;
    request.binding = sample.task->task.binding;
  }
  store_.execute("INSERT INTO requests VALUES (?,?,?,'reset',0,'',?)",
    {actor.principal, id, digest, std::to_string(seconds_now())});
  int64_t until_ns = 0;
  if (soft) {
    soft_window_.reset();
    if (sample.task && sample.task->task.status == Task::RUNNING &&
      !sample.task->task.continuous_follow && sample.task->task.path.empty() &&
      safety.at("drive_mode") == "AUTO" && safety.at("estop_latched") == false &&
      safety.at("estop_active") == false && binding_ && *binding_ == sample.task->task.binding)
    {
      const auto until = Clock::now() + 3000ms;
      soft_window_ = SoftWindow{until, lease_epoch_, control_revision_,
        sample.task->task.execution_epoch, sample.task->task.task_id};
      until_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(until.time_since_epoch()).count();
    }
  }
  lock.unlock();
  bool continued = false;
  const auto result = [&]() -> std::string {
      if (soft) {
        const auto answer = ros_.set_soft_estop(generation, true, until_ns);
        return answer ? (answer->success ? "" : answer->error_code) : "RESET_UNCONFIRMED";
      }
      const auto answer = ros_.reset_estop(generation, clear, proceed ? id : "");
      if (!answer) {return "RESET_UNCONFIRMED";}
      if (!answer->success) {return answer->error_code;}
      if (!proceed || answer->status.continue_request_id != id) {return "";}
      // The arbiter reply and the Task status travel independently. Wait only for
      // the matching post-reset view. Never replay the mutation on timeout.
      const auto limit = Clock::now() + 220ms;
      while (Clock::now() < limit) {
        const auto view = ros_.sample().task;
        if (view && view->reset_request_id == id && view->soft_continue_generation == generation) {
          lock.lock();
          const bool valid = soft_window_ && Clock::now() < soft_window_->until &&
            soft_window_->control_revision == control_revision_ && held(actor, body) &&
            binding_ && *binding_ == request.binding && !fault_;
          lock.unlock();
          if (!valid) {break;}
          const auto outcome = ros_.mutate(request);
          if (!outcome) {return "RESET_UNCONFIRMED";}
          continued = outcome->accepted;
          break;
        }
        std::this_thread::sleep_for(5ms);
      }
      return "";
    }();
  lock.lock();
  if (!soft || !result.empty()) {soft_window_.reset();}

  safety = update_safety(ros_.sample());
  if (state_.at("safety") != safety) {
    delta({{"safety", safety}});
  }
  auto reply = result.empty() ?
    Reply{200, {{"vehicle_id", vehicle_id}, {"safety", safety}}} :
    error(result, id, {{"safety", safety}});
  if (!soft && result.empty()) {reply.body["reset_outcome"] = continued ? "CONTINUED" : "RESET_ONLY";}
  store_.execute("UPDATE requests SET status=?, response=? WHERE principal=? AND id=?",
    {std::to_string(reply.status), reply.body.dump(), actor.principal, id});
  return reply;
}

Reply Api::map_write(std::unique_lock<std::mutex> & lock, const std::string & path,
  const Json & body, const Actor & actor, const std::string & id, const std::string & digest,
  std::uint64_t expected, const std::optional<Store::Row> & prior)
{
  if (!prior && !held(actor, body)) {
    return error("LEASE_EXPIRED", id);
  }
  if (!prior && expected != control_revision_) {
    return error("STALE_REVISION", id, {{"control", control()}});
  }
  if (!maps_.ready()) {
    return error("NOT_READY", id);
  }
  sync_job();
  const auto & active = state_.at("active_task");
  const bool stopped_route = path != "/maps/save" && active.is_object() && active["status"] == "BLOCKED";
  if (!prior && (maps_.busy() || (!active.is_null() && !stopped_route))) {
    return error("TASK_BUSY", id);
  }
  VehicleMaps::Begin::Request request;
  request.vehicle_id = vehicle_id;
  request.principal = actor.principal;
  request.lease_id = string(body, "lease_id");
  request.lease_epoch = number(body, "lease_epoch");
  request.expected_revision = expected;
  request.lookup_only = prior.has_value();
  auto & wire = request.job;
  wire.job_id = prior ? prior->at(1) : uuid();
  const bool initial = path == "/localization/initial_pose";
  const bool mode = path == "/localization/mode";
  if (mode && !maps_.mode_control() && !prior) {
    return error("FEATURE_DISABLED", id);
  }
  wire.type = initial ? "initial_pose" : mode ? "localization_mode" :
    path == "/maps/load" ? "map_load" : "map_save";
  Json job = {{"job_id",wire.job_id},{"type",wire.type},{"status","ACCEPTED"},
    {"stage","QUEUED"},{"error",nullptr}};
  if (initial) {
    wire.binding = parse_binding(body.at("binding"));
    if (!wire.binding.coordinate_epoch && binding_) {
      wire.binding.coordinate_epoch = binding_->coordinate_epoch;
    }
    if (!prior && (!binding_ || wire.binding != *binding_ || binding_->kind != wire.binding.SAVED_MAP)) {
      return error("MAP_BINDING_MISMATCH", id, {{"current_binding", current_binding()}});
    }
    auto pose = body.at("pose");
    if (!normalize_goal(pose)) {
      return error("INVALID_ARGUMENT", id);
    }
    wire.pose.x_m = finite(pose, "x_m");
    wire.pose.y_m = finite(pose, "y_m");
    wire.pose.yaw_rad = finite(pose, "yaw_rad");
    job["binding"] = binding_json(wire.binding);
    job["pose"] = std::move(pose);
  } else if (mode) {
    wire.requested_mode = string(body, "mode");
    job["requested_mode"] = wire.requested_mode;
    if (wire.requested_mode == "saved_map") {
      wire.map_id = string(body, "map_id");
      wire.version = string(body, "version");
      job.update({{"map_id",wire.map_id},{"version",wire.version}});
    } else if (body.contains("map_id") || body.contains("version")) {
      return error("INVALID_ARGUMENT", id);
    }
  } else {
    wire.map_id = string(body, "map_id");
    wire.version = string(body, "version");
    job.update({{"map_id",wire.map_id},{"version",wire.version}});
  }
  Reply reply{202,{{"vehicle_id",vehicle_id},{"job",job}}};
  if (prior) {
    reply.body = Json::parse(prior->at(3));
  } else {
    const auto created = std::to_string(seconds_now());
    Transaction tx(store_);
    store_.execute("DELETE FROM jobs WHERE created<=?",{std::to_string(seconds_now()-request_window)});
    store_.execute("INSERT INTO jobs VALUES (?,?,?)",{wire.job_id,job.dump(),created});
    store_.execute("INSERT INTO requests VALUES (?,?,?,?,0,?,?)",
      {actor.principal,id,digest,wire.job_id,reply.body.dump(),created});
    tx.commit();
  }
  lock.unlock();
  auto response = maps_.start(request);
  for (int attempt = 0; attempt < 4 && response && !request.lookup_only &&
    response->error_code == "LEASE_EXPIRED"; ++attempt)
  {
    std::this_thread::sleep_for(40ms);
    lock.lock();
    const bool authorized = held(actor, body) && control_revision_ == expected;
    lock.unlock();
    if (!authorized) {
      break;
    }
    response = maps_.start(request);
  }
  lock.lock();
  if (!response) {
    return error("TIMEOUT", id);
  }
  if (!response->accepted && !prior) {
    Transaction tx(store_);
    store_.execute("DELETE FROM jobs WHERE id=?", {wire.job_id});
    store_.execute("DELETE FROM requests WHERE principal=? AND id=?", {actor.principal,id});
    tx.commit();
    return error(response->error_code.empty() ? "UPSTREAM_FAILED" : response->error_code, id);
  }
  if (!response->accepted && response->error_code != "NOT_FOUND") {
    return error(response->error_code.empty() ? "UPSTREAM_FAILED" : response->error_code, id);
  }
  store_.execute("UPDATE requests SET status=202 WHERE principal=? AND id=?", {actor.principal,id});
  sync_job();
  return reply;
}

void Api::sync_job()
{
  auto job = maps_.job();
  if (job.is_null() && maps_.ready()) {
    last_job_ = nullptr;
  }
  if (!job.is_null() && job != last_job_) {
    store_.execute("UPDATE jobs SET body=? WHERE id=?",
      {job.dump(),job.at("job_id").get<std::string>()});
    last_job_ = std::move(job);
  }
}

bool Api::consume_media(const std::string & principal, std::size_t count, bool video)
{
  const auto now = Clock::now();
  auto & peer = budgets_[principal];
  // Continuous 5/10 Mbit/s refill. Permit one bounded recovery AU per
  // viewer without making every >625 kB IDR permanently unsendable.
  constexpr double rate = 625000;
  const auto can_send = [&](Budget & bucket, int viewers) {
      const auto elapsed = std::chrono::duration<double>(now - bucket.since).count();
      bucket.bytes = std::max(0., bucket.bytes - rate * viewers * elapsed);
      bucket.since = now;
      const auto capacity = video ? 1048576. + 2048 + 4 : rate;
      return bucket.bytes + count <= viewers * capacity;
    };
  if (!can_send(peer, 1) || !can_send(vehicle_budget_, 2)) {
    return false;
  }
  peer.bytes += count;
  vehicle_budget_.bytes += count;
  return true;
}

bool Api::fleet_reader(const std::string & terminal) const
{
  return !fleet_session_.empty() && (terminal == fleet_publisher_ ||
    std::ranges::find(fleet_readers_, terminal) != fleet_readers_.end());
}

bool Api::fleet_writer(const Actor & actor) const
{
  return !fleet_session_.empty() && actor.terminal == fleet_publisher_ &&
         (!actor.code_pair || actor.role == "operator");
}

std::optional<Reply> Api::fleet_publish_access(std::string_view authorization)
{
  std::lock_guard lock(mutex_);
  const auto actor = authenticate(bearer(authorization));
  if (!actor) {
    return error("UNAUTHORIZED");
  }
  if (!fleet_writer(*actor)) {
    return error("FORBIDDEN");
  }
  return std::nullopt;
}

const Json * Api::fleet_grid(const Json & reference) const
{
  const auto found = fleet_grids_.find(string(reference, "vehicle_id"));
  if (found != fleet_grids_.end()) {
    for (const auto & grid : found->second) {
      if (grid.at("binding") == reference.at("binding") &&
        grid.at("grid_revision") == reference.at("grid_revision")) {
        return &grid;
      }
    }
  }
  return nullptr;
}

Json Api::fleet_store_grid(const std::string & id, const Json & grid)
{
  if (!grid.is_object() || grid.value("vehicle_id",id) != id ||
    string(grid, "encoding") != "occupancy_png8" || !parse_binding(grid.at("binding")).coordinate_epoch ||
    !grid.at("png_base64").is_string() || grid.at("png_base64").get_ref<const std::string &>().size() > 349528 ||
    !grid.at("png_base64").get_ref<const std::string &>().starts_with("iVBORw0KGgo") ||
    !number(grid,"grid_revision") || grid.dump().size() > 360000) {
    throw std::invalid_argument("Invalid fleet grid");
  }
  Json reference = {{"vehicle_id",id},{"binding",grid.at("binding")},{"grid_revision",grid.at("grid_revision")}};
  if (const auto * known = fleet_grid(reference)) {
    if (*known != grid) {
      throw std::invalid_argument("Conflicting immutable fleet grid");
    }
    return reference;
  }
  if (!fleet_grids_.contains(id) && fleet_grids_.size() >= 128) {
    throw std::invalid_argument("Fleet grid cache capacity reached");
  }
  auto & frames = fleet_grids_[id];
  if (frames.size() == 3) {
    const Json * active = nullptr;
    const Json * reference = nullptr;
    if (!fleet_view_.is_null()) {
      const auto & view = fleet_view_.at("view");
      if (view.contains("reference_grid_ref") && view.at("reference_grid_ref").is_object()) {
        reference = fleet_grid(view.at("reference_grid_ref"));
      }
      for (const auto & member : view.at("members")) {
        if (member.at("vehicle_id") == id && member.contains("grid_ref") && member.at("grid_ref").is_object()) {
          active = fleet_grid(member.at("grid_ref"));
          break;
        }
      }
    }
    const auto oldest = std::ranges::find_if(frames, [&](const Json & frame) {
      return &frame != active && &frame != reference;
    });
    frames.erase(oldest);
  }
  frames.push_back(grid);
  return reference;
}

Reply Api::fleet_grid_read(const std::string & path, std::string_view etag, bool reference_only)
{
  const auto query = path.find("?revision=");
  if (query == std::string::npos || (reference_only ? query != 0 : !identifier(path.substr(0,query)))) {
    return error("INVALID_ARGUMENT");
  }
  const auto id = path.substr(0,query);
  const auto rev = path.substr(query+10);
  decimal(rev);
  if (!fleet_view_.is_null()) {
    const auto & view = fleet_view_.at("view");
    if (reference_only) {
      const auto ref = view.value("reference_grid_ref", Json(nullptr));
      if (ref.is_object() && ref.at("grid_revision") == rev) {
        if (const auto * grid = fleet_grid(ref)) {
          const auto tag = "\"" + sha256("reference:" + ref.dump()) + "\"";
          return tag == etag ? Reply{304,nullptr,tag} : Reply{200,*grid,tag};
        }
      }
      return error("NOT_FOUND");
    }
    for (const auto & member : view.at("members")) {
      if (member.at("vehicle_id") == id && member.contains("grid_ref") && member["grid_ref"].is_object() &&
        member["grid_ref"].at("grid_revision") == rev) {
        if (const auto * grid = fleet_grid(member["grid_ref"])) {
          const auto tag = "\"" + sha256(member["grid_ref"].dump()) + "\"";
          return tag == etag ? Reply{304,nullptr,tag} : Reply{200,*grid,tag};
        }
      }
    }
  }
  return error("NOT_FOUND");
}

Reply Api::fleet_publish(std::string_view authorization, Json snapshot, const std::string & grid_vehicle)
{
  std::lock_guard serial(writes_);
  std::lock_guard lock(mutex_);
  const auto actor = authenticate(bearer(authorization));
  if (!actor) {
    return error("UNAUTHORIZED");
  }
  if (!fleet_writer(*actor)) {
    return error("FORBIDDEN");
  }
  if (!grid_vehicle.empty()) {
    return {200,fleet_store_grid(grid_vehicle,snapshot)};
  }
  if (string(snapshot, "fleet_session_id") != fleet_session_) {
    return error("FORBIDDEN");
  }
  const auto leader = number(snapshot, "leader_epoch");
  const auto revision = number(snapshot, "revision");
  auto & view = snapshot.at("view");
  // Only the configured mirror publisher can attest the shared writer. A
  // reader copying the snapshot (even with a vehicle lease) cannot do so.
  const auto writer = view.value("writer_terminal_id", fleet_publisher_);
  if (!identifier(writer)) {
    return error("INVALID_ARGUMENT");
  }
  if (leader == fleet_leader_ && writer != fleet_control_terminal_) {
    return error("STALE_FLEET_CONTEXT");
  }
  number(view, "reference_version");
  auto & members = view.at("members");
  if (!leader || !members.is_array() || members.size() > 64 || snapshot.size() != 4) {
    return error("INVALID_ARGUMENT");
  }
  if (!fleet_digest_.empty() && (leader < fleet_leader_ || (leader == fleet_leader_ && revision < fleet_revision_))) {
    return error("STALE_FLEET_CONTEXT");
  }
  std::vector<std::string> ids;
  for (auto & member : members) {
    const auto key = string(member, "vehicle_id");
    if (!identifier(key) || !member.at("online").is_boolean() ||
      !member.at("registration").is_object() || std::ranges::find(ids, key) != ids.end()) {
      return error("INVALID_ARGUMENT");
    }
    ids.push_back(key);
    if (member.contains("grid") && member.at("grid").is_object()) {
      if (member.at("grid").at("binding") != member.at("binding")) {
        return error("INVALID_ARGUMENT");
      }
      member["grid_ref"] = fleet_store_grid(key, member.at("grid"));
      member["grid"] = nullptr;
    } else if (member.contains("grid_ref") && !member.at("grid_ref").is_null()) {
      const auto & ref = member.at("grid_ref");
      if (string(ref,"vehicle_id") != key || !number(ref,"grid_revision") || ref.at("binding") != member.at("binding")) {
        return error("INVALID_ARGUMENT");
      }
      if (!fleet_grid(ref)) {
        return error("FLEET_GRID_REQUIRED");
      }
    }
  }
  if (view.contains("reference_grid") && view.at("reference_grid").is_object()) {
    const auto anchor = string(view,"anchor_vehicle_id");
    if (!identifier(anchor)) {
      return error("INVALID_ARGUMENT");
    }
    const auto ref = fleet_store_grid(anchor, view.at("reference_grid"));
    if (view.contains("reference_grid_ref") && view.at("reference_grid_ref") != ref) {
      return error("INVALID_ARGUMENT");
    }
    view["reference_grid_ref"] = ref;
    view["reference_grid"] = nullptr;
  }
  if (view.contains("reference_grid_ref") && !view.at("reference_grid_ref").is_null()) {
    const auto & ref = view.at("reference_grid_ref");
    if (string(ref,"vehicle_id") != string(view,"anchor_vehicle_id") ||
      !identifier(string(ref,"vehicle_id")) || !number(ref,"grid_revision") ||
      !parse_binding(ref.at("binding")).coordinate_epoch)
    {
      return error("INVALID_ARGUMENT");
    }
    if (!fleet_grid(ref)) {
      return error("FLEET_GRID_REQUIRED");
    }
  }
  const auto digest = sha256(snapshot.dump());
  if (!fleet_digest_.empty() && (leader < fleet_leader_ ||
    (leader == fleet_leader_ && (revision < fleet_revision_ ||
    (revision == fleet_revision_ && digest != fleet_digest_))))) {
    return error("STALE_FLEET_CONTEXT");
  }
  if (digest != fleet_digest_) {
    const Json floor = {{"leader_epoch",std::to_string(leader)}, {"revision",std::to_string(revision)},
      {"digest",digest}, {"writer_terminal_id",writer}};
    store_.execute("INSERT OR REPLACE INTO config(key,value) VALUES(?,?)",
      {"fleet_view:" + fleet_session_, floor.dump()});
  }
  fleet_view_ = std::move(snapshot);
  fleet_control_terminal_ = writer;
  fleet_leader_ = leader;
  fleet_revision_ = revision;
  fleet_digest_ = digest;
  fleet_seen_ = Clock::now();
  return {200, {{"fleet_session_id",fleet_session_},{"leader_epoch",std::to_string(leader)},
    {"revision",std::to_string(revision)}}};
}

Reply Api::fleet_follow_write(std::unique_lock<std::mutex> & lock, const std::string & path,
  const Json & body, const Actor & actor, const std::string & id, const std::string & digest,
  const std::optional<Store::Row> & prior)
{
  using Request = RosAdapter::FleetFollow::Request;
  const bool start = path == "/tasks";
  const bool update = path.ends_with("/reference");
  const auto & ctx = body.at("fleet_context");
  Request request;
  request.operation = start ? Request::START : update ? Request::UPDATE : Request::RESUME;
  request.vehicle_id = vehicle_id;
  request.principal = actor.principal;
  request.request_id = id;
  request.lease_id = string(body,"lease_id");
  request.lease_epoch = number(body,"lease_epoch");
  request.expected_revision = number(body,"expected_revision");
  request.task_id = start ? "" : operation_id(path,"/tasks/",update ? "/reference" : "/resume");
  request.binding = parse_binding(body.at("binding"));
  request.fleet_session_id = string(ctx,"fleet_session_id");
  request.leader_epoch = number(ctx,"leader_epoch");
  request.reference_version = number(ctx,"reference_version");
  request.registration_revision = number(ctx,"registration_revision");
  request.reference_seq = number(body,"reference_seq");
  request.expires_at_unix_ms = number(body,"expires_at_unix_ms");
  const auto & ttl = body.at("ttl_ms");
  if (!ttl.is_number_unsigned() || ttl < 1 || ttl > 600 || !request.reference_seq || !request.binding.coordinate_epoch) {
    return error("INVALID_ARGUMENT",id);
  }
  request.ttl_ms = ttl.get<std::uint32_t>();
  const auto & goal = body.at("goal");
  request.goal.x_m = finite(goal,"x_m");
  request.goal.y_m = finite(goal,"y_m");
  request.goal.yaw_rad = finite(goal,"yaw_rad");
  const auto now_ms = static_cast<std::uint64_t>(
    std::chrono::duration_cast<std::chrono::milliseconds>(Wall::now().time_since_epoch()).count());
  const char * denied = nullptr;
  if (!held(actor,body)) {
    denied = "LEASE_EXPIRED";
  } else if (!binding_ || *binding_ != request.binding) {
    denied = "MAP_BINDING_MISMATCH";
  } else if (!fleet_context_matches(actor,ctx,body.at("binding"),true)) {
    denied = "STALE_FLEET_CONTEXT";
  } else if (request.expires_at_unix_ms <= now_ms || request.expires_at_unix_ms > now_ms + request.ttl_ms + 25) {
    denied = "STALE_REFERENCE";
  } else if ((start || update) && request.expected_revision != control_revision_) {
    denied = "STALE_REVISION";
  } else if (!update && maps_.enabled() && maps_.busy()) {
    denied = "NOT_READY";
  }
  if (denied && !prior) {
    return error(denied,id);
  }
  request.lookup_only = prior && denied;
  if (!update && !prior) {
    store_.execute("INSERT INTO requests VALUES (?,?,?,?,0,'',?)",
      {actor.principal,id,digest,std::to_string(request.binding.coordinate_epoch),std::to_string(seconds_now())});
  }
  lock.unlock();
  auto result = ros_.fleet_follow(request);
  lock.lock();
  if (!result) {
    return error("TIMEOUT",id);
  }
  if (!result->accepted) {
    const auto & code = result->error_code;
    if (!update && code != "STORAGE_FAILED" && code != "RECOVERY_REQUIRED") {
      store_.execute("DELETE FROM requests WHERE principal=? AND id=?", {actor.principal,id});
    }
    return error(request.lookup_only && code == "NOT_FOUND" ? denied : code,id);
  }
  Reply reply{update ? 200u : 202u, {{"vehicle_id",vehicle_id},{"task",task_json(result->task)}}};
  if (!update) {
    store_.execute("UPDATE requests SET status=?,response=? WHERE principal=? AND id=?",
      {std::to_string(reply.status),reply.body.dump(),actor.principal,id});
  }
  return reply;
}

Reply Api::fleet_read(std::string_view etag, bool refs)
{
  if (fleet_view_.is_null()) {
    return {204,nullptr};
  }
  const bool stale = Clock::now() - fleet_seen_ >= 3s;
  auto reply = fleet_view_;
  std::string layer_tag;
  if (!refs) {
    auto & view = reply.at("view");
    if (view.contains("reference_grid_ref") && view.at("reference_grid_ref").is_object()) {
      if (const auto * grid = fleet_grid(view.at("reference_grid_ref"))) {
        view["reference_grid"] = *grid;
        layer_tag += "reference/";
      }
    }
    for (auto & member : view.at("members")) {
      if (member.contains("grid_ref") && member["grid_ref"].is_object()) {
        if (const auto * grid = fleet_grid(member["grid_ref"])) {
          member["grid"] = *grid;
          layer_tag += string(member,"vehicle_id") + "/";
        }
      }
    }
  }
  const auto tag = "\"" + fleet_digest_ + (refs ? "-refs" : "-" + sha256(layer_tag)) +
    (stale ? "-stale\"" : "-live\"");
  if (tag == etag) {
    return {304,nullptr,tag};
  }
  reply["stale"] = stale;
  return {200,std::move(reply),tag};
}

bool Api::fleet_context_matches(const Actor & actor, const Json & context, const Json & binding,
  bool allow_private_follow) const
{
  const auto session = string(context, "fleet_session_id");
  const auto leader = number(context,"leader_epoch");
  if (!leader || !number(context,"reference_version") || !number(context,"registration_revision")) {
    return false;
  }
  // The private sidecar's session is exactly its authenticated terminal_id.
  // Never reinterpret the configured shared session as private, even offline.
  // Task binds the first reference to its principal, lease and immutable context.
  if (session != fleet_session_) {
    return allow_private_follow && session == actor.terminal;
  }
  if (fleet_view_.is_null() || Clock::now() - fleet_seen_ >= 3s ||
    actor.terminal != fleet_control_terminal_ || leader != fleet_leader_) {
    return false;
  }
  const auto & view = fleet_view_.at("view");
  if (context.at("reference_version") != view.at("reference_version")) {
    return false;
  }
  for (const auto & member : view.at("members")) {
    if (member.at("vehicle_id") == vehicle_id) {
      const auto & registration = member.at("registration");
      return member.at("online") == true && member.at("binding") == binding &&
        registration.at("status") == "VALID" &&
        registration.at("registration_revision") == context.at("registration_revision");
    }
  }
  return false;
}

Reply Api::map_preview(const Actor & actor, std::string_view etag)
{
  {
    std::lock_guard lock(mutex_);
    auto & limit = budgets_[actor.principal];
    const auto now = Clock::now();
    if (now - limit.map_request < 1s) {
      return error("QUOTA_EXCEEDED");
    }
    limit.map_request = now;
  }
  auto data = maps_.preview();
  if (data.is_null()) {
    return {204,nullptr};
  }
  data["vehicle_id"] = vehicle_id;
  const auto serialized = data.dump();
  const auto tag = '"' + sha256(serialized) + '"';
  if (etag == tag) {
    return {304,nullptr,tag};
  }
  std::lock_guard lock(mutex_);
  if (!consume_media(actor.principal,serialized.size())) {
    return error("QUOTA_EXCEEDED");
  }
  return {200,std::move(data),tag};
}

Json Api::open_media(Stream & stream, const Json & object, bool map)
{
  std::lock_guard lock(mutex_);
  try {
    if (string(object,"type") != "auth" || string(object,"vehicle_id") != vehicle_id ||
      object.contains("after"))
    {
      return error("UNAUTHORIZED").body;
    }
    const auto access = string(object,"access_token");
    if (!secret(access,64)) {
      return error("UNAUTHORIZED").body;
    }
    stream.token_hash = sha256(access);
    stream.unpair_generation = unpair_generation_;
    auto actor = authenticate(stream.token_hash);
    if (!actor || (map ? !maps_.enabled() : media_.profiles().empty())) {
      return error(actor ? "FORBIDDEN" : "UNAUTHORIZED").body;
    }
    auto & peers = map ? map_peers_ : media_peers_;
    if (peers.size() >= 2 || peers.contains(actor->principal)) {
      return error("QUOTA_EXCEEDED").body;
    }
    peers.emplace(actor->principal,true);
    (map ? stream.map_principal : stream.media_principal) = actor->principal;
    return {{"type","ready"},{"vehicle_id",vehicle_id},{"epoch",epoch_}};
  } catch (const std::exception &) {
    return error("UNAUTHORIZED").body;
  }
}

Api::MapFrame Api::prepare_map(const std::string & after_revision)
{
  auto data = maps_.preview(after_revision, true);
  if (data.is_null()) {return {};}
  if (data.is_boolean()) {return {after_revision, {}};}
  auto revision = data.at("grid_revision").get<std::string>();
  data["vehicle_id"] = vehicle_id;
  Json frame{{"type", "map"}, {"vehicle_id", vehicle_id}, {"data", std::move(data)}};
  return {std::move(revision), frame.dump()};
}

bool Api::allow_map(const Stream & stream, std::size_t bytes)
{
  std::lock_guard lock(mutex_);
  return authenticate(stream.token_hash) && consume_media(stream.map_principal, bytes);
}

void Api::close_map(Stream & stream)
{
  std::lock_guard lock(mutex_);
  map_peers_.erase(stream.map_principal);
  stream.map_principal.clear();
}

Json Api::media_command(Stream & stream, const Json & object)
{
  std::lock_guard lock(mutex_);
  std::string id;
  try {
    id = request_id(object);
    if (stream.media_principal.empty() || !authenticate(stream.token_hash)) {
      return error("UNAUTHORIZED",id).body;
    }
    const auto type = string(object,"type");
    if (type == "unsubscribe") {
      const auto sub_id = string(object,"subscription_id");
      for (std::size_t i=0; i<stream.media_subscriptions.size(); ++i) {
        auto & sub = stream.media_subscriptions[i];
        if (sub.id == sub_id) {
          media_.release(i, sub.recognition);
          sub = {};
          return {{"type","unsubscribed"},{"vehicle_id",vehicle_id},{"request_id",id},
            {"subscription_id",sub_id}};
        }
      }
      return error("NOT_FOUND",id).body;
    }
    if (type == "subscribe") {
      const auto name = string(object,"stream_id");
      const auto level = string(object,"profile");
      const auto & profiles = state_.at("capabilities").at("media_profiles");
      for (std::size_t i=0; i<profiles.size(); ++i) {
        const auto & profile = profiles[i];
        if (profile["stream_id"] == name && profile["profile"] == level) {
          const auto slot = name == "front_rgb" ? 0u : name == "front_depth" ? 1u : 2u;
          auto & sub = stream.media_subscriptions[slot];
          if ((!sub.id.empty() && sub.profile != i) ||
            (slot < 2 && !stream.media_subscriptions[1-slot].id.empty()))
          {
            return error("QUOTA_EXCEEDED",id).body;
          }
          if (sub.id.empty()) {
            const auto key = uuid();
            sub.recognition = level == "recognition_hevc";
            media_.retain(slot, sub.recognition);
            sub.id = key;
            sub.profile = i;
            sub.seen = Clock::now();
            if (!slot) {
              if (auto current = media_.frame(0)) {sub.last = current->sequence;}
            }
          }
          auto actual = profile;
          for (const auto * key : {"stream_id","stream","profile","encoding","source"}) {
            actual.erase(key);
          }
          return {{"type","subscribed"},{"vehicle_id",vehicle_id},{"request_id",id},
            {"subscription_id",sub.id},{"stream_id",name},{"stream",profile["stream"]},
            {"profile",level},{"actual",std::move(actual)}};
        }
      }
      return error("UNSUPPORTED_PROFILE",id).body;
    }
  } catch (const std::exception &) {
    return error("INVALID_ARGUMENT",id).body;
  }
  return error("INVALID_ARGUMENT",id).body;
}

std::string Api::media_frame(Stream & stream, bool & text)
{
  std::unique_lock lock(mutex_);
  if (!stream_valid_after_unpair(stream)) {
    return {};
  }
  const auto count = stream.media_subscriptions.size();
  for (std::size_t pass=0; pass<count; ++pass) {
    const auto i = stream.next_media++ % count;
    auto & sub = stream.media_subscriptions[i];
    if (sub.id.empty()) {
      continue;
    }
    const bool recognize = sub.recognition && state_["vision"]["phase"] == "RUNNING" &&
      state_["vision"]["input_error_code"].is_null();
    if (sub.recognition && !recognize) {sub.sent.clear();}
    const auto frame = media_.frame(i);
    if (!frame || frame->sequence <= sub.last) {
      if (!i && Clock::now() - sub.seen > 3s) {
        Json ended{{"type","stream_ended"},{"vehicle_id",vehicle_id},
          {"subscription_id",sub.id},{"reason",media_.video_error()}};
        media_.release(i, sub.recognition);
        sub = {};
        text = true;
        return ended.dump();
      }
      if (recognize) {
        for (auto it = sub.sent.rbegin(); it != sub.sent.rend(); ++it) {
          auto result = media_.recognition(*it,vehicle_id);
          if (result.is_null() || result["vision_id"] != state_["vision"]["current_vision_id"]) {
            continue;
          }
          result["subscription_id"] = sub.id;
          sub.sent.erase(sub.sent.begin(), it.base());
          auto packet = result.dump();
          if (packet.size() <= 16384 && consume_media(stream.media_principal,packet.size())) {
            text = true;
            return packet;
          }
          break;
        }
      }
      continue;
    }
    sub.last = frame->sequence;
    sub.seen = Clock::now();
    if (!i) {
      if (sub.encoder != frame->encoder || frame->au_seq != sub.au_seq + 1) {
        sub.waiting_idr = true;
        sub.sent.clear();
      }
      sub.encoder = frame->encoder;
      sub.au_seq = frame->au_seq;
      if (sub.waiting_idr && !frame->keyframe) {
        media_.request_idr();
        continue;
      }
    }
    auto header = frame->header;
    const auto & profile = state_.at("capabilities").at("media_profiles").at(sub.profile);
    header.update(Json{{"vehicle_id",vehicle_id},{"subscription_id",sub.id},
      {"stream_id",profile["stream_id"]},{"stream",profile["stream"]},
      {"profile",profile["profile"]},{"encoding",profile["encoding"]},
      {"frame_seq",std::to_string(sub.sequence + 1)},{"payload_bytes",frame->payload.size()}});
    const auto serialized = header.dump();
    const auto n = serialized.size();
    if (n > 2048 || !consume_media(stream.media_principal,4+n+frame->payload.size(),i == 0)) {
      if (!i) {
        sub.waiting_idr = true;
        sub.sent.clear();
      }
      continue;
    }
    ++sub.sequence;
    sub.waiting_idr = false;
    if (recognize) {
      sub.sent.push_back(std::move(header));
      if (sub.sent.size() > 12) {sub.sent.pop_front();}
    }
    lock.unlock();
    std::string packet;
    packet.reserve(4+n+frame->payload.size());
    for (const auto shift : {24,16,8,0}) {
      packet += static_cast<char>((n >> shift)&255);
    }
    packet += serialized;
    packet += frame->payload;
    return packet;
  }
  return {};
}

void Api::close_media(Stream & stream)
{
  std::lock_guard lock(mutex_);
  if (stream.media_principal.empty()) {
    return;
  }
  for (std::size_t i=0; i<stream.media_subscriptions.size(); ++i) {
    if (!stream.media_subscriptions[i].id.empty()) {
      media_.release(i, stream.media_subscriptions[i].recognition);
      stream.media_subscriptions[i] = {};
    }
  }
  media_peers_.erase(stream.media_principal);
  stream.media_principal.clear();
}

void Api::expire()
{
  if (!lease_) {
    return;
  }
  if (lease_->expires > Clock::now() &&
    store_.one("SELECT 1 FROM pairings WHERE principal=? AND role='operator'", {lease_->holder.principal}))
  {
    return;
  }
  set_counter("control_revision", control_revision_ + 1);
  ++control_revision_;
  lease_.reset();
  publish_lease();
  delta({{"control", control()}});
}

void Api::read_binding(const RosAdapter::State & sample)
{
  if (!sample.ready) {
    return;
  }
  const auto age = ros_.age_ms(sample.ready->stamp);
  if (!age || *age > 800) {
    return;
  }
  if (!binding_ || *binding_ != sample.ready->binding) {
    // Scope new writes to the coordinate frame current at the observed control revision.
    set_counter("control_revision", control_revision_ + 1);
    ++control_revision_;
    binding_ = sample.ready->binding;
    binding_changed_ = true;
    publish_lease();
    // The state reconciliation publishes the new binding and control revision together.
  }
}

void Api::publish_lease()
{
  RosAdapter::Lease message;
  message.revision = control_revision_;
  message.lease_epoch = lease_epoch_;
  message.active = lease_ && lease_->expires > Clock::now() && !fault_;
  if (message.active) {
    message.principal = lease_->holder.principal;
    message.lease_id = lease_->id;
  }
  ros_.publish_lease(message);
  next_lease_ = Clock::now() + 100ms;
}

void Api::tick()
{
  std::lock_guard lock(mutex_);
  try {
    if (!fault_) {
      reconcile();
    }
  } catch (const std::exception &) {
    fault_ = true;
    RCLCPP_ERROR(ros_.get_logger(), "Gateway stopped renewing leases after a local state failure");
  }
  if (Clock::now() >= next_lease_ && rclcpp::ok()) {
    publish_lease();
  }
}

Json Api::update_safety(const RosAdapter::State & sample)
{
  auto fresh = [this](const auto & value, auto threshold) {
      if (!value) {
        return false;
      }
      const auto age = ros_.age_ms(value->stamp);
      return age && *age <= threshold;
    };
  const bool drive_fresh = fresh(sample.drive, 250) && sample.drive->board_feedback &&
    sample.drive->board_online && sample.drive->state_fresh;
  const bool arbiter_fresh = fresh(sample.arbiter, 250);
  const bool safe_fresh = drive_fresh && arbiter_fresh && sample.arbiter->health_fresh;
  const auto source = arbiter_fresh ? velocity_source(sample.arbiter->source) : Json(nullptr);
  const auto tri = [](bool valid, bool value) {return valid ? Json(value) : Json(nullptr);};
  const auto combine = [](const Json & a, const Json & b) {
      if (a == true || b == true) {return Json(true);}
      return a == false && b == false ? Json(false) : Json(nullptr);
    };
  const bool board = sample.drive && sample.drive->board_feedback;
  const auto configured = board && fresh(sample.drive, 250) ?
    tri(sample.drive->body_estop_config_known, sample.drive->body_estop_configured) : Json(nullptr);
  Json mode = nullptr;
  if (board && drive_fresh && sample.drive->mode_valid &&
    !(sample.drive->parking_mode && sample.drive->automatic_mode))
  {
    mode = sample.drive->parking_mode ? "PARK" :
      sample.drive->automatic_mode ? "AUTO" : "MANUAL";
  }
  const auto remote = board && drive_fresh ?
    tri(sample.drive->remote_estop_valid, sample.drive->remote_estop) : Json(nullptr);
  const auto physical = board && drive_fresh && configured != false ?
    tri(sample.drive->body_estop_valid, sample.drive->body_estop) : Json(nullptr);
  const auto expected_physical = configured == false ? Json(false) :
    configured == true || physical == true ? physical : Json(nullptr);
  const auto chassis = combine(remote, expected_physical);
  const auto soft = arbiter_fresh ? Json(sample.arbiter->app_soft_estop_active) : Json(nullptr);
  Json safety = {{"estop_active", combine(chassis, soft)},
    {"estop_latched", arbiter_fresh ? Json(sample.arbiter->estop_latched) : Json(nullptr)},
    {"standstill_confirmed", drive_fresh ?
      tri(sample.drive->standstill_valid, sample.drive->standstill) : Json(nullptr)},
    {"arbiter_standstill_confirmed", arbiter_fresh && sample.arbiter->health_fresh ?
      Json(sample.arbiter->standstill_confirmed) : Json(nullptr)},
    {"drive_feedback_fresh", safe_fresh}, {"velocity_source", source},
    {"drive_mode", mode}, {"remote_estop_active", remote}, {"body_estop_active", physical},
    {"body_estop_configured", configured}, {"chassis_estop_active", chassis},
    {"app_soft_estop_active", soft}};
  const auto now = Clock::now();
  const auto ns = std::chrono::duration_cast<std::chrono::nanoseconds>(now.time_since_epoch()).count();
  if (soft_window_ && (now >= soft_window_->until || !lease_ || lease_->expires <= now ||
    soft_window_->lease_epoch != lease_epoch_ || soft_window_->control_revision != control_revision_ ||
    mode != "AUTO" || chassis != false || !safe_fresh || !sample.drive->healthy))
  {
    soft_window_.reset();
  }
  const bool available = soft_window_ && soft == true && sample.task &&
    sample.task->task.vehicle_id == vehicle_id && sample.task->task.status == Task::WAIT_ESTOP &&
    sample.task->task.task_id == soft_window_->task_id &&
    sample.task->task.execution_epoch == soft_window_->execution_epoch &&
    sample.task->eligibility_sample_ns <= ns && ns - sample.task->eligibility_sample_ns < 250000000 &&
    sample.task->soft_continue_generation &&
    sample.task->soft_continue_generation == sample.arbiter->estop_generation &&
    sample.task->reset_request_id.empty() && binding_ && sample.task->task.binding == *binding_ &&
    safety.at("standstill_confirmed") == true;
  // A countdown change alone must not invalidate an otherwise valid reset.
  safety["soft_continue_available"] = state_.contains("safety") &&
    state_.at("safety").value("soft_continue_available", false);
  safety["revision"] = std::to_string(safety_revision_);
  const auto generation = sample.arbiter ? sample.arbiter->estop_generation : 0;
  if (!state_.contains("safety") || safety != state_.at("safety") ||
    generation != safety_generation_)
  {
    set_counter("safety_revision", safety_revision_ + 1);
    safety["revision"] = std::to_string(++safety_revision_);
    safety_generation_ = generation;
  }
  safety["soft_continue_available"] = available;
  return safety;
}

void Api::reconcile()
{
  if (maps_.enabled()) {
    sync_job();
  }
  auto sample = ros_.sample(true);
  read_binding(sample);
  expire();
  if (sample.events_lost) {
    soft_window_.reset();
    epoch_ = uuid();
    revision_ = 0;
    history_.clear();
  }
  const auto ready_age = sample.ready ? ros_.age_ms(sample.ready->stamp) : std::nullopt;
  const auto drive_age = sample.drive ? ros_.age_ms(sample.drive->stamp) : std::nullopt;
  const auto scope = ready_age && *ready_age <= 800 ? current_binding() : Json(nullptr);
  const bool ready_fresh = !scope.is_null();
  const bool ready = ready_fresh && sample.ready->localization_ready && sample.ready->tf_ready;
  const bool navigation = ready && sample.ready->costmap_ready && sample.ready->navigation_ready;
  const bool drive_fresh = drive_age && *drive_age <= 250;
  auto safety = update_safety(sample);
  const bool safe_fresh = safety.at("drive_feedback_fresh").get<bool>();
  Json replace = Json::object();
  const auto method = ready ? sample.ready->localization_method : "";
  const bool method_known = method == "MAPLESS" || method == "SLAM" || method == "RTK";
  Json localization = {{"ready", ready}, {"binding", scope},
    {"method", method_known ? Json(method) : Json(nullptr)},
    {"confidence", nullptr}, {"rtk_mode", nullptr}};
  if (ready_fresh && binding_ && sample.ready->binding == *binding_) {
    const auto evidence = maps_.archive_evidence(*binding_);
    if (evidence.revoked) {
      localization["map_digest_revoked"] = true;
    } else if (!evidence.digest.empty()) {
      localization["map_digest"] = evidence.digest;
    }
  }
  const auto & old_control = state_.at("control");
  if (old_control.at("revision") != std::to_string(control_revision_)) {
    replace["control"] = control();
  }
  // Keep probing live services on every tick, even with no WSS peers. Only
  // copy the full capabilities (including media profiles) on a transition.
  const auto & capabilities = state_.at("capabilities");
  Json changed_capabilities;
  const auto capability = [&](const char * key, const auto & value) {
      const auto it = capabilities.find(key);
      if (it == capabilities.end() || *it != value) {
        if (changed_capabilities.is_null()) {
          changed_capabilities = capabilities;
        }
        changed_capabilities[key] = value;
      }
    };
  const auto program_age = sample.program ? ros_.age_ms(sample.program->stamp) : std::nullopt;
  const bool program_fresh = program_age && *program_age <= 1000 &&
    sample.program->vehicle_id == vehicle_id;
  const auto mode = maps_.enabled() ? maps_.fresh_mode() : std::nullopt;
  const bool program_stopped = program_fresh && sample.program->state == "STOPPED";
  const auto activity_age = sample.navigation_activity ?
    ros_.age_ms(sample.navigation_activity->stamp) : std::nullopt;
  const bool activity_fresh = activity_age && *activity_age <= 750 &&
    sample.navigation_activity->vehicle_id == vehicle_id;
  const auto vision_age = sample.vision ? ros_.age_ms(sample.vision->stamp) : std::nullopt;
  const auto * vision = vision_age && *vision_age <= 500 && sample.vision->vehicle_id == vehicle_id &&
    ros_.vision_ready() ? &*sample.vision : nullptr;
  const bool soft_estop = ros_.soft_estop_ready();
  capability("program_control", program_fresh && ros_.program_ready());
  const auto modes = drive_modes(ros_, sample);
  const bool teleop_ready = ros_.teleop_ready() && modes != 0;
  if (joystick_ && (!teleop_ready || joystick_->driver != sample.drive->driver_instance ||
    joystick_->chassis_type != sample.drive->chassis_type || joystick_->modes != modes))
  {
    joystick_.reset();
  }
  capability("teleop", teleop_ready);
  capability("chassis_type", drive_identified(ros_, sample) ? sample.drive->chassis_type : std::string{});
  capability("control_modes", modes ? Json(sample.drive->control_modes) : Json::array());
  capability("vision_control", vision && vision->available);
  capability("app_soft_estop", soft_estop);
  capability("task_continue", false);
  capability("fleet_continuous_follow", ros_.fleet_follow_ready());
  capability("localization_mode_control", maps_.mode_control());
  if (!changed_capabilities.is_null()) {
    replace["capabilities"] = std::move(changed_capabilities);
  }
  const char * chassis = "UNKNOWN";
  const bool board_live = drive_fresh && sample.drive->board_feedback &&
    sample.drive->board_online && sample.drive->state_fresh;
  if (board_live && sample.drive->chassis_fault_valid)
  {
    chassis = sample.drive->chassis_fault ? "FAULT" : "ONLINE";
  }
  // Stage only changed fields, retaining a single atomic delta and its history.
  const auto stage = [&](const char * key, auto && value) {
      const auto it = state_.find(key);
      if (it == state_.end() || *it != value) {
        replace[key] = std::forward<decltype(value)>(value);
      }
    };
  if (ready && !program_stopped && (method == "MAPLESS" || method == "SLAM") &&
    sample.match_quality && Clock::now() - sample.quality_received <= 500ms)
  {
    // Publish at the existing 5 Hz sampling cadence. Clear invalid data immediately.
    const auto previous = state_.find("localization");
    if (Clock::now() >= next_samples_) {
      localization["confidence"] = *sample.match_quality;
    } else if (previous != state_.end() && previous->is_object() && previous->contains("confidence") &&
      previous->contains("binding") && previous->at("binding") == scope &&
      previous->contains("method") && previous->at("method") == method)
    {
      localization["confidence"] = previous->at("confidence");
    }
  }
  stage("localization", std::move(localization));
  stage("safety", std::move(safety));
  static const Json unknown_program = program_json(nullptr);
  static const Json unknown_vision = vision_json(nullptr);
  if (program_fresh) {
    stage("program", program_json(&*sample.program));
  } else {
    stage("program", unknown_program);
  }
  if (vision) {
    stage("vision", vision_json(vision));
  } else {
    stage("vision", unknown_vision);
  }
  stage("mode", program_stopped ? "STANDBY" :
    mode.value_or(!maps_.enabled() && ready ? "LOCALIZING" : "STANDBY"));
  stage("localization_mode_fresh", program_stopped || mode.has_value());
  stage("navigation_goal_activity", activity_fresh ? sample.navigation_activity->activity : "UNKNOWN");
  stage("health", Json{{"navigation", navigation ? "READY" : "UNAVAILABLE"},
    {"localization", ready ? "READY" : "UNAVAILABLE"},
    {"drive", !safe_fresh ? "UNKNOWN" : sample.drive->healthy ? "READY" : "DEGRADED"},
    {"lidar", sample.lidar}, {"lidar_detail", sample.lidar_detail},
    {"chassis", chassis},
    {"battery_pct", board_live && sample.battery_pct ? Json(*sample.battery_pct) : Json(nullptr)}});
  if (!pose_.is_null() && (binding_changed_ ||
    (replace.contains("localization") && !ready)))
  {
    pose_ = nullptr;
    ++pose_seq_;
    replace["pose"] = nullptr;
  }
  binding_changed_ = false;
  delta(std::move(replace));
  if (sample.events_lost && sample.task) {
    sample.updates = {*sample.task};
  }
  for (const auto & view : sample.updates) {
    const auto & item = view.task;
    if (item.vehicle_id != vehicle_id) {
      continue;
    }
    auto detail = task_json(item, view.resume_allowed, view.resume_block_reason);
    if (latest_task_ != detail) {
      latest_task_ = detail;
      Json active = {{"active_task", terminal(item) ? Json(nullptr) : detail}};
      delta(std::move(active), std::move(detail));
    }
  }

  if (Clock::now() < next_samples_) {
    return;
  }
  next_samples_ = Clock::now() + 200ms;
  Json speed = nullptr, pose = nullptr;
  if (sample.odom && sample.odom->header.frame_id == "odom" && sample.odom->child_frame_id == "base_link") {
    const auto age = ros_.age_ms(sample.odom->header.stamp);
    const auto & t = sample.odom->twist.twist;
    // Wheel telemetry is observational. A non-AUTO selector cannot grant motion.
    const bool wheels = board_live && sample.drive->standstill_valid;
    if (wheels && age && *age <= 500 &&
      std::isfinite(t.linear.x) && std::isfinite(t.angular.z))
    {
      speed = {{"linear_x_mps", t.linear.x}, {"angular_z_rad_s", t.angular.z},
        {"age_ms", *age}, {"stamp", ros_time(sample.odom->header.stamp)}};
    }
  }
  if (ready && sample.pose && sample.pose->header.frame_id == "map" &&
    sample.pose->child_frame_id == "base_link")
  {
    const auto age = ros_.age_ms(sample.pose->header.stamp);
    const auto & pos = sample.pose->pose.pose.position;
    const auto & q = sample.pose->pose.pose.orientation;
    const auto norm = q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w;
    if (age && *age <= 500 && std::isfinite(pos.x) && std::isfinite(pos.y) &&
      std::isfinite(norm) && std::abs(norm - 1.) < .01)
    {
      const auto yaw = std::atan2(2 * (q.w*q.z + q.x*q.y), 1 - 2 * (q.y*q.y + q.z*q.z));
      pose = {{"x_m", pos.x}, {"y_m", pos.y}, {"yaw_rad", yaw}, {"age_ms", *age},
        {"stamp", ros_time(sample.pose->header.stamp)}, {"binding", scope}};
    }
  }
  auto replace_sample = [](Json & previous, Json value, const char * field, std::uint64_t & seq) {
      if (previous.is_null() != value.is_null() ||
        (!value.is_null() && previous.at("stamp") != value.at("stamp")))
      {
        ++seq;
      }
      if (value.is_object()) {
        value[field] = std::to_string(seq);
      }
      previous = std::move(value);
    };
  replace_sample(speed_, std::move(speed), "speed_seq", speed_seq_);
  replace_sample(pose_, std::move(pose), "pose_seq", pose_seq_);
}

void Api::delta(Json replace, Json task)
{
  if (replace.empty() && task.is_null()) {
    return;
  }
  for (const auto & [key, value] : replace.items()) {
    if (key != "pose") {
      state_[key] = value;
    }
  }
  Json event = {{"type", "delta"}, {"vehicle_id", vehicle_id}, {"epoch", epoch_},
    {"revision", std::to_string(++revision_)}, {"server_at", datetime()}, {"replace", std::move(replace)}};
  if (!task.is_null()) {
    event["task_update"] = std::move(task);
  }
  history_.push_back({Clock::now(), std::move(event)});
  while (history_.size() > 4096 || (history_.size() > 1 &&
    history_.front().at + 2min < Clock::now()))
  {
    history_.pop_front();
  }
}

Json Api::current_binding() const {return binding_ ? public_binding(*binding_) : Json(nullptr);}

Json Api::nx_resources() const
{
  if (nx_snapshot_path_.empty()) {
    return nullptr;
  }
  std::ifstream input(nx_snapshot_path_, std::ios::binary);
  char buffer[1024];
  input.read(buffer, sizeof(buffer));
  const auto size = input.gcount();
  if (size <= 0 || size == static_cast<std::streamsize>(sizeof(buffer)) || input.bad()) {
    return nullptr;
  }
  const auto sample = Json::parse(buffer, buffer + size, nullptr, false);
  if (!sample.is_object() || !sample.contains("vehicle_id") || sample["vehicle_id"] != vehicle_id ||
    !sample.contains("sampled_at") || !sample["sampled_at"].is_string() ||
    sample["sampled_at"].get_ref<const std::string &>().empty())
  {
    return nullptr;
  }
  Json result{{"sampled_at", sample["sampled_at"]}};
  for (const auto * field : {"cpu_pct", "gpu_pct", "memory_pct", "cpu_temp_c", "gpu_temp_c"}) {
    const bool percent = std::string_view(field).ends_with("_pct");
    result[field] = nullptr;
    if (sample.contains(field) && sample[field].is_number()) {
      const auto value = sample[field].get<double>();
      if (std::isfinite(value) && value >= (percent ? 0 : -50) && value <= (percent ? 100 : 200)) {
        result[field] = value;
      }
    }
  }
  return result;
}

Json Api::snapshot() const
{
  auto result = state_;
  result.update(Json{{"vehicle_id", vehicle_id}, {"name", name_}, {"api", 1},
      {"cursor", {{"epoch", epoch_}, {"revision", std::to_string(revision_)}}},
      {"server_at", datetime()}, {"pose", pose_}, {"speed", speed_}, {"nx_resources", nx_resources()}});
  return result;
}

Json Api::resync() const
{
  return {{"type", "resync_required"}, {"vehicle_id", vehicle_id}};
}

bool Api::cursor_ok(const Stream & stream)
{
  while (!history_.empty() && history_.front().at + 2min < Clock::now()) {
    history_.pop_front();
  }
  return stream.epoch == epoch_ && stream.revision <= revision_ &&
         stream.revision >= revision_ - history_.size();
}

Json Api::open(Stream & stream, const Json & object)
{
  std::lock_guard lock(mutex_);
  try {
    if (string(object, "type") != "auth" || string(object, "vehicle_id") != vehicle_id) {
      return error("UNAUTHORIZED").body;
    }
    const auto token = string(object, "access_token");
    if (!secret(token, 64) || !authenticate(sha256(token))) {
      return error("UNAUTHORIZED").body;
    }
    stream.token_hash = sha256(token);
    stream.unpair_generation = unpair_generation_;
    if (lease_ && soft_window_) {
      const auto actor = authenticate(stream.token_hash);
      if (actor && actor->principal == lease_->holder.principal) {soft_window_.reset();}
    }
    stream.epoch = epoch_;
    stream.revision = revision_;
    if (object.contains("after") && !object.at("after").is_null()) {
      const auto & after = object.at("after");
      stream.epoch = string(after, "epoch");
      stream.revision = number(after, "revision");
    }
    if (!cursor_ok(stream)) {
      return resync();
    }
    return {{"type", "ready"}, {"vehicle_id", vehicle_id}, {"epoch", epoch_}};
  } catch (const std::exception &) {
    return error("UNAUTHORIZED").body;
  }
}

std::vector<Json> Api::events(Stream & stream)
{
  std::lock_guard lock(mutex_);
  if (!stream_valid_after_unpair(stream) || !cursor_ok(stream)) {
    return {resync()};
  }
  std::vector<Json> events;
  const auto first = history_.size() - (revision_ - stream.revision);
  const auto count = std::min<std::size_t>(32, history_.size() - first);
  for (std::size_t index = first; index < first + count; ++index) {
    events.push_back(history_[index].event);
    ++stream.revision;
  }
  if (stream.revision != revision_) {
    return events;
  }
  if (stream.pose_seq != pose_seq_) {
    events.push_back({{"type", "pose"}, {"vehicle_id", vehicle_id}, {"pose", pose_}});
    stream.pose_seq = pose_seq_;
  }
  if (stream.speed_seq != speed_seq_) {
    events.push_back({{"type", "speed"}, {"vehicle_id", vehicle_id}, {"epoch", epoch_},
      {"speed_seq", std::to_string(speed_seq_)}, {"speed", speed_}});
    stream.speed_seq = speed_seq_;
  }
  return events;
}

bool Api::stream_valid_after_unpair(Stream & stream)
{
  if (stream.unpair_generation == unpair_generation_) {
    return true;
  }
  if (!authenticate(stream.token_hash)) {
    return false;
  }
  stream.unpair_generation = unpair_generation_;
  return true;
}

std::optional<Json> Api::heartbeat(const Stream & stream)
{
  Json result{{"type", "heartbeat"}, {"vehicle_id", vehicle_id}, {"server_at", datetime()}};
  try {
    std::lock_guard lock(mutex_);
    const auto actor = authenticate(stream.token_hash);
    if (!actor) {return std::nullopt;}
    if (!stream.media_principal.empty() || !stream.map_principal.empty()) {return result;}
    // Per-connection data must never enter the shared snapshot or replay log.
    result["terminal_id"] = actor->terminal;
    result["permissions"] = session_permissions(*actor);
  } catch (const std::exception &) {
    return std::nullopt;
  }
  result["nx_resources"] = nx_resources();
  return result;
}
}
