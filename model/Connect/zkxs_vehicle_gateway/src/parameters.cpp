#include "zkxs_vehicle_gateway/parameters.hpp"
#include "zkxs_vehicle_gateway/media.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <future>
#include <numbers>
#include <random>
#include <sys/stat.h>
#include <unistd.h>
#include <rclcpp/parameter_map.hpp>
#include <yaml-cpp/yaml.h>

namespace zkxs_vehicle_gateway
{
namespace
{
using namespace std::chrono_literals;
using Json = VehicleParameters::Json;
constexpr auto mola_module = "mola::LidarOdometry:lidar_odom";

Json schema(const char * type, double min, double max, const char * unit = "")
{
  return {{"type", type}, {"min", min}, {"max", max}, {"unit", unit}};
}

bool accepts(const Json & field, const Json & value)
{
  if (field.value("nullable", false) && value.is_null()) {
    return true;
  }
  if (field["type"] == "boolean") {
    return value.is_boolean();
  }
  if (field["type"] == "string") {
    const auto & choices = field["choices"];
    return value.is_string() && std::find(choices.begin(), choices.end(), value) != choices.end();
  }
  if (!value.is_number() || (field["type"] == "integer" && !value.is_number_integer()) ||
    !field.contains("min") || !field.contains("max"))
  {
    return false;
  }
  const auto numeric = value.get<double>();
  return std::isfinite(numeric) && numeric >= field["min"].get<double>() &&
         numeric <= field["max"].get<double>();
}

template<typename Service>
typename Service::Response::SharedPtr call(
  rclcpp::Client<Service> & client, typename Service::Request::SharedPtr request,
  std::chrono::milliseconds budget = 800ms)
{
  if (!client.service_is_ready()) {
    return {};
  }
  auto pending = client.async_send_request(std::move(request));
  if (pending.wait_for(budget) != std::future_status::ready) {
    client.remove_pending_request(pending);
    return {};
  }
  return pending.get();
}

Json value_of(const rclcpp::Parameter & param)
{
  switch (param.get_type()) {
    case rclcpp::ParameterType::PARAMETER_BOOL: return param.as_bool();
    case rclcpp::ParameterType::PARAMETER_INTEGER: return param.as_int();
    case rclcpp::ParameterType::PARAMETER_DOUBLE: return param.as_double();
    case rclcpp::ParameterType::PARAMETER_STRING: return param.as_string();
    default: return nullptr;
  }
}

rcl_interfaces::msg::Parameter wire_value(const char * key, const Json & shape, const Json & value)
{
  if (shape["type"] == "boolean") {
    return rclcpp::Parameter(key, value.get<bool>()).to_parameter_msg();
  }
  if (shape["type"] == "integer") {
    return rclcpp::Parameter(key, value.get<std::int64_t>()).to_parameter_msg();
  }
  if (shape["type"] == "string") {
    return rclcpp::Parameter(key, value.get<std::string>()).to_parameter_msg();
  }
  return rclcpp::Parameter(key, value.get<double>()).to_parameter_msg();
}

bool confirmed(const std::string & group, const Json & requested, const Json & actual)
{
  if (group != "camera_rgb") {
    return requested == actual;
  }
  for (const auto & [key, value] : requested.items()) {
    if (!value.is_null() && value != actual.at(key)) {
      return false;
    }
  }
  return true;
}
}

VehicleParameters::VehicleParameters(rclcpp::Node & node, const VehicleMedia & media,
  std::filesystem::path startup_file, Authorize can_stage, ConfirmStartup confirm_startup,
  const Json & pending_nav2)
: node_(node), media_(media), startup_file_(std::move(startup_file)), can_stage_(std::move(can_stage)),
  confirm_startup_(std::move(confirm_startup))
{
  const auto metres = schema("number", -200.0, 200.0, "m");
  add("box", {
    {"enabled", "box_filter.enabled", {{"type", "boolean"}}},
    {"mode", "box_filter.mode", {{"type", "string"}, {"choices", {"keep_inside", "exclude_inside"}}}},
    {"min_x_m", "box_filter.min_x_m", metres}, {"max_x_m", "box_filter.max_x_m", metres},
    {"min_y_m", "box_filter.min_y_m", metres}, {"max_y_m", "box_filter.max_y_m", metres},
    {"min_z_m", "box_filter.min_z_m", metres}, {"max_z_m", "box_filter.max_z_m", metres}},
    "/pointcloud_filter");
  add("camera_rgb", {
    {"enabled", "", {{"type", "boolean"}}},
    {"exposure", "", {{"type", "integer"}, {"nullable", true}, {"unit", "device"}}},
    {"gain", "", {{"type", "integer"}, {"nullable", true}, {"unit", "device"}}}});
  camera_read_ = node_.create_client<CameraRead>("/camera/p1_rgb_state");
  camera_write_ = node_.create_client<CameraWrite>("/camera/p1_rgb_apply");
  add("mola_gicp", {
    {"max_icp_iterations", "", schema("integer", 1, 64, "iterations")},
    {"decimated_points_map", "", schema("integer", 100, 50000, "points")},
    {"decimated_points_icp", "", schema("integer", 100, 50000, "points")}});
  mola_read_ = node_.create_client<MolaRead>("/mola_runtime_param_get");
  mola_write_ = node_.create_client<MolaWrite>("/mola_runtime_param_set");
  add("nav2_goal_progress", {
    {"xy_goal_tolerance", "goal_checker.xy_goal_tolerance", schema("number", 0.01, 1.0, "m")},
    {"yaw_goal_tolerance", "goal_checker.yaw_goal_tolerance",
      schema("number", 0.01, std::numbers::pi, "rad")},
    {"required_movement_radius", "progress_checker.required_movement_radius",
      schema("number", 0.01, 1.0, "m")},
    {"required_movement_angle", "progress_checker.required_movement_angle",
      schema("number", 0.01, std::numbers::pi, "rad")},
    {"movement_time_allowance", "progress_checker.movement_time_allowance", schema("number", 1, 60, "s")}},
    "/controller_server", {{"goal_checker.plugin", "zkxs_dwb_hot::HotGoalChecker"},
      {"progress_checker.plugin", "zkxs_dwb_hot::HotProgressChecker"}});
  const auto score = schema("number", 0, 100);
  const auto obstacle = schema("number", 0.02, 100);
  add("nav2_critics", {
    {"path_align", "FollowPath.PathAlign.scale", score},
    {"goal_align", "FollowPath.GoalAlign.scale", score},
    {"path_dist", "FollowPath.PathDist.scale", score},
    {"goal_dist", "FollowPath.GoalDist.scale", score},
    {"base_obstacle", "FollowPath.BaseObstacle.scale", obstacle},
    {"obstacle_footprint", "FollowPath.ObstacleFootprint.scale", obstacle}},
    "/controller_server", {{"FollowPath.plugin", "zkxs_dwb_hot::HotDwbLocalPlanner"}});
  groups_.at("mola_gicp").defaults = {{"max_icp_iterations", 16},
    {"decimated_points_map", 10000}, {"decimated_points_icp", 3000}};
  nav2_file_ = node_.declare_parameter<std::string>("nav2_config_file", "");
  for (const auto * key : {"nav2_goal_progress", "nav2_critics"}) {
    auto & group = groups_.at(key);
    group.nav2 = true;
    if (pending_nav2.contains(key)) {group.startup = pending_nav2.at(key);}
  }
  refresh_nav2();
  if (std::filesystem::exists(startup_file_)) {
    std::ifstream stream(startup_file_);
    const auto saved = Json::parse(stream);
    if (saved.contains("mola_gicp")) {
      groups_.at("mola_gicp").startup = saved.at("mola_gicp");
    }
  }
  worker_ = std::jthread([this](std::stop_token stop) {run(stop);});
}

VehicleParameters::~VehicleParameters() = default;

namespace
{
std::string nav_text(const std::filesystem::path & path)
{
  if (std::filesystem::is_symlink(path) || !std::filesystem::is_regular_file(path)) {
    throw std::runtime_error("Expected regular file: " + path.string());
  }
  std::ifstream stream(path, std::ios::binary);
  stream.exceptions(std::ios::badbit | std::ios::failbit);
  return {std::istreambuf_iterator<char>(stream), std::istreambuf_iterator<char>()};
}

Json controller_params(const std::filesystem::path & path)
{
  auto params = Json::object();
  const auto nodes = rclcpp::parameter_map_from_yaml_file(path, "/controller_server");
  for (const auto & param : nodes.at("/controller_server")) {
    params[param.get_name()] = value_of(param);
  }
  return params;
}

YAML::Node scalar_at(YAML::Node current, std::string name)
{
  while (current.IsMap()) {
    if (auto direct = current[name]; direct && direct.IsScalar()) {return direct;}
    const auto dot = name.find('.');
    if (dot == std::string::npos) {break;}
    current.reset(current[name.substr(0, dot)]);
    name.erase(0, dot + 1);
  }
  throw std::runtime_error("Missing numeric YAML field " + name);
}
}

void VehicleParameters::refresh_nav2()
{
  if (nav2_file_.empty()) {return;}
  const auto factory = nav2_file_.parent_path() / "nav2.default.yaml";
  try {
    const auto runtime = nav_text(nav2_file_), defaults = nav_text(factory);
    if (runtime == nav2_source_ && defaults == factory_source_) {return;}
    const auto config = controller_params(nav2_file_), base = controller_params(factory);
    for (const auto * key : {"nav2_goal_progress", "nav2_critics"}) {
      auto & g = groups_.at(key);
      for (const auto & [name, plugin] : g.required_parameters) {
        if (config.at(name) != plugin || base.at(name) != plugin) {
          throw std::runtime_error("Unsupported " + name);
        }
      }
      Json values = Json::object(), initial = Json::object();
      for (const auto & field : g.fields) {
        values[field.key] = config.at(field.parameter);
        initial[field.key] = base.at(field.parameter);
        if (!accepts(field.schema, initial.at(field.key)) || !accepts(field.schema, values.at(field.key))) {
          throw std::runtime_error(std::string("Invalid parameter ") + field.parameter);
        }
      }
      if (g.runtime != values || g.defaults != initial) {++g.revision;}
      g.runtime = std::move(values);
      g.defaults = std::move(initial);
      if (!g.startup.is_null() && g.startup.at("values") != g.runtime) {
        g.startup = nullptr;  // A manual edit superseded a pending save.
      }
    }
    nav2_source_ = runtime;
    factory_source_ = defaults;
  } catch (const std::exception & e) {
    RCLCPP_ERROR_THROTTLE(node_.get_logger(), *node_.get_clock(), 10000, "Nav2 configuration: %s", e.what());
    nav2_source_.clear();
    factory_source_.clear();
    for (const auto * key : {"nav2_goal_progress", "nav2_critics"}) {
      auto & g = groups_.at(key);
      if (!g.runtime.is_null()) {++g.revision;}
      g.runtime = g.defaults = nullptr;
    }
  }
}

void VehicleParameters::write_nav2(Group & group, const Json & item)
{
  refresh_nav2();
  if (group.runtime.is_null() || group.runtime != item.at("previous") ||
    group.defaults != item.at("defaults"))
  {
    throw std::runtime_error("Nav2 configuration changed during apply");
  }
  // Patch scalar tokens only. Do not re-emit lists, comments, quoted footprints or substitutions.
  auto source = nav2_source_;
  const auto params = YAML::Load(source)["controller_server"]["ros__parameters"];
  std::map<std::size_t, std::pair<std::string, std::string>, std::greater<>> edits;
  for (const auto & field : group.fields) {
    const auto & value = item.at("values").at(field.key);
    if (group.runtime.at(field.key) == value) {continue;}
    const auto scalar = scalar_at(params, field.parameter);
    const auto pos = static_cast<std::size_t>(scalar.Mark().pos);
    const auto old = scalar.Scalar();
    if (old.empty() || source.compare(pos, old.size(), old) != 0) {
      throw std::runtime_error("Expected a plain numeric scalar");
    }
    edits.emplace(pos, std::make_pair(old, Json(value.get<double>()).dump()));
  }
  if (edits.empty()) {return;}
  for (const auto & [pos, edit] : edits) {source.replace(pos, edit.first.size(), edit.second);}
  auto name = (nav2_file_.parent_path() / ".nav2.yaml.XXXXXX").string();
  int fd = ::mkstemp(name.data());
  if (fd < 0) {throw std::runtime_error("Cannot stage Nav2 file");}
  try {
    struct stat info{};
    if (::stat(nav2_file_.c_str(), &info) || ::fchmod(fd, info.st_mode & 0777) ||
      ::write(fd, source.data(), source.size()) != static_cast<ssize_t>(source.size()) || ::fsync(fd))
    {
      throw std::runtime_error("Cannot write Nav2 file");
    }
    const int closed = ::close(fd);
    fd = -1;
    if (closed) {throw std::runtime_error("Cannot close Nav2 file");}
    const auto check = controller_params(name);
    for (const auto & field : group.fields) {
      if (check.at(field.parameter) != item.at("values").at(field.key)) {
        throw std::runtime_error("Nav2 staged values differ from request");
      }
    }
    if (nav_text(nav2_file_) != nav2_source_ ||
      nav_text(nav2_file_.parent_path() / "nav2.default.yaml") != factory_source_)
    {
      throw std::runtime_error("Concurrent Nav2 edit");
    }
    std::filesystem::rename(name, nav2_file_);
  } catch (...) {
    if (fd >= 0) {::close(fd);}
    ::unlink(name.c_str());
    throw;
  }
  nav2_source_ = std::move(source);
  group.runtime = item.at("values");
}

VehicleParameters::Json VehicleParameters::startup_values(const Group & group)
{
  if (group.nav2) {return group.runtime;}
  return group.startup.is_null() ? Json(nullptr) : group.startup.at("values");
}

void VehicleParameters::add(std::string group, std::vector<Field> fields, const std::string & node,
  std::map<std::string, std::string> required_parameters)
{
  auto & record = groups_[std::move(group)];
  std::random_device entropy;
  record.revision = (static_cast<std::uint64_t>(entropy()) << 32) | entropy();
  record.fields = std::move(fields);
  record.required_parameters = std::move(required_parameters);
  if (!node.empty()) {
    record.getter = node_.create_client<Get>(node + "/get_parameters");
    record.setter = node_.create_client<Set>(node + "/set_parameters_atomically");
    record.read = std::make_shared<Get::Request>();
    for (const auto & field : record.fields) {
      record.read->names.emplace_back(field.parameter);
    }
    for (const auto & [key, value] : record.required_parameters) {
      (void)value;
      record.read->names.push_back(key);
    }
  }
}

VehicleParameters::Json VehicleParameters::describe(const Group & group) const
{
  const auto fresh = std::chrono::steady_clock::now() - group.sampled_at <= 3s;
  const auto live = fresh && !group.effective.is_null();
  const auto staged = !group.startup.is_null() && !group.startup.value("confirmed", false);
  const auto startup = startup_values(group);
  const bool can_stage = !group.defaults.is_null() && can_stage_() &&
    (!group.nav2 || (!group.getter->service_is_ready() && !group.setter->service_is_ready()));
  Json view = {{"group_revision", std::to_string(group.revision)},
    {"available", !group.uncertain && (!group.nav2 || !group.defaults.is_null()) &&
      (live || can_stage)},
    {"effective_values", live ? group.effective : Json(nullptr)},
    {"pending_values", staged ? startup : Json(nullptr)}, {"startup_values", startup}};
  if (group.nav2) {
    view["configuration_source"] = "nav2.yaml";
    if (group.defaults.is_null()) {view["configuration_error"] = "NAV2_CONFIG_INVALID";}
  }
  return view;
}

std::optional<VehicleParameters::Json> VehicleParameters::view(const std::string & group)
{
  const std::lock_guard lock(mutex_);
  const auto it = groups_.find(group);
  if (it == groups_.end()) {
    return std::nullopt;
  }
  if (it->second.nav2) {refresh_nav2();}
  auto view = describe(it->second);
  view["default_values"] = it->second.defaults;
  view["fields"] = Json::object();
  for (const auto & field : it->second.fields) {
    view["fields"][field.key] = field.schema;
  }
  if (group == "camera_rgb") {
    view["camera_rgb"] = std::chrono::steady_clock::now() - it->second.sampled_at <= 3s ?
      it->second.camera_facts : Json(nullptr);
  }
  return view;
}

std::string VehicleParameters::submit(
  const std::string & key, const Json & request, const std::string & revision, const Json & values,
  Authorize authorize, Record record, Complete complete)
{
  const std::lock_guard lock(mutex_);
  const auto found = groups_.find(key);
  if (found == groups_.end()) {
    return "INVALID_ARGUMENT";
  }
  auto & group = found->second;
  if (group.nav2) {refresh_nav2();}
  const auto baseline = describe(group);
  if (baseline["available"] != true && !group.uncertain) {
    return "NOT_READY";
  }
  if (group.uncertain) {
    return "UPSTREAM_UNCONFIRMED";
  }
  if (revision != std::to_string(group.revision)) {
    return "STALE_REVISION";
  }
  if (group.busy) {
    return "PARAMETER_GROUP_BUSY";
  }
  Json startup;
  auto target = values;
  if (group.nav2) {
    if (!values.is_object() || values.empty()) {return "INVALID_ARGUMENT";}
    target = group.runtime;
    for (const auto & [name, value] : values.items()) {
      if (!target.contains(name)) {return "INVALID_ARGUMENT";}
      target[name] = value.is_null() ? group.defaults.at(name) : value;
    }
    startup = {{"request", request}, {"values", target}, {"previous", group.runtime},
      {"defaults", group.defaults}, {"confirmed", false}};
  }
  if (!target.is_object() || target.size() != group.fields.size()) {
    return "INVALID_ARGUMENT";
  }
  for (const auto & field : group.fields) {
    if (!target.contains(field.key) || !accepts(field.schema, target[field.key])) {
      return "INVALID_ARGUMENT";
    }
  }
  if (key == "box" && (values["min_x_m"] > values["max_x_m"] ||
    values["min_y_m"] > values["max_y_m"] || values["min_z_m"] > values["max_z_m"]))
  {
    return "INVALID_ARGUMENT";
  }
  if (key == "mola_gicp" && values["decimated_points_icp"] > values["decimated_points_map"]) {
    return "INVALID_ARGUMENT";
  }
  work_.push_back({key, request, target, baseline["effective_values"], std::move(authorize),
    std::move(complete), std::move(startup)});
  try {
    record(baseline);
  } catch (...) {
    work_.pop_back();
    throw;
  }
  group.busy = true;
  wake_.notify_one();
  return {};
}

std::optional<VehicleParameters::Json> VehicleParameters::startup_result(
  const std::string & key, const std::string & request)
{
  const std::lock_guard lock(mutex_);
  const auto & group = groups_.at(key);
  if (group.nav2) {refresh_nav2();}
  auto result = describe(group);
  if (group.startup.is_null() || group.startup.at("request").at("token") != request) {
    result["status"] = "FAILED";
    result["error"] = {{"code", "SUPERSEDED"}, {"message", "A later setting replaced this startup configuration"}};
    return result;
  }
  if (group.startup.value("confirmed", false)) {
    result["effective_values"] = startup_values(group);
    result["status"] = "APPLIED";
    result["error"] = nullptr;
    return result;
  }
  return std::nullopt;
}

void VehicleParameters::save_startup(const std::string & key, const Json & item)
{
  auto & group = groups_.at(key);
  if (group.nav2) {
    write_nav2(group, item);
    group.startup = item;
    group.startup_reported = false;
    ++group.revision;
    return;
  }
  auto saved = Json::object();
  for (const auto & [name, group] : groups_) {
    if (!group.nav2 && !group.startup.is_null()) {
      saved[name] = group.startup;
    }
  }
  saved[key] = item;
  auto temporary = startup_file_;
  temporary += ".tmp";
  std::ofstream output(temporary, std::ios::trunc);
  output.exceptions(std::ios::badbit | std::ios::failbit);
  output << saved.dump() << '\n';
  output.close();
  std::filesystem::rename(temporary, startup_file_);
  group.startup = item;
  group.startup_reported = false;
  ++group.revision;
}

std::optional<VehicleParameters::Json> VehicleParameters::read(const Group & group)
{
  if (!group.getter || !group.setter->service_is_ready()) {
    return std::nullopt;
  }
  const auto result = call(*group.getter, group.read);
  if (!result || result->values.size() != group.read->names.size()) {
    return std::nullopt;
  }
  std::size_t offset = group.fields.size();
  for (const auto & [key, expected] : group.required_parameters) {
    (void)key;
    const auto & param = result->values[offset++];
    if (param.type != rcl_interfaces::msg::ParameterType::PARAMETER_STRING ||
      param.string_value != expected)
    {
      return std::nullopt;
    }
  }
  Json values = Json::object();
  for (std::size_t i = 0; i < group.fields.size(); ++i) {
    const auto & field = group.fields[i];
    const auto & wire = result->values[i];
    const auto value = value_of(rclcpp::Parameter::from_parameter_msg(
      rcl_interfaces::msg::Parameter().set__name(field.parameter).set__value(wire)));
    if (value.is_null()) {
      return std::nullopt;
    }
    values[field.key] = value;
  }
  return values;
}

std::optional<VehicleParameters::Json> VehicleParameters::read_camera(Group & group, std::string * token)
{
  std::optional<Json> effective;
  Json facts = nullptr;
  Json data = Json::object();
  if (camera_write_->service_is_ready()) {
    const auto reader = media_.live_reader();
    const auto response = call(*camera_read_, std::make_shared<CameraRead::Request>());
    if (response && response->success) {
      data = Json::parse(response->data);
      effective = data.at("values");
      if (token) {
        *token = data.value("p1_applied_token", "");
      }
      facts = {{"stream_active", data.at("stream_active")},
        {"driver_preview_only", data.at("preview_only")}, {"auto_exposure", data.at("auto_exposure")}};
      facts["driver_dependencies"] = data.value("driver_dependencies", Json(nullptr));
      // AE adjustments are feedback, not stable manual configuration values.
      if (facts["auto_exposure"] != false) {
        (*effective)["exposure"] = nullptr;
        (*effective)["gain"] = nullptr;
      }
      std::size_t other_subscriptions = 0;
      facts["nv12_readers"] = data.contains("nv12_readers") ? data.at("nv12_readers") : Json(0);
      const auto & dependencies = facts.at("driver_dependencies");
      const bool independent = dependencies.is_object() &&
        dependencies.contains("depth_registration") && dependencies.at("depth_registration") == false &&
        dependencies.contains("colored_point_cloud") && dependencies.at("colored_point_cloud") == false &&
        dependencies.contains("d2c_viewer") && dependencies.at("d2c_viewer") == false;
      // A live encoder proves a recent claim from this pool. Require the
      // same instance across the service read and a unique local graph owner.
      bool own_notice = false;
      for (const auto & [topic, types] : node_.get_topic_names_and_types()) {
        (void)types;
        if (topic.starts_with("/camera/color/")) {
          const auto subs = node_.get_subscriptions_info_by_topic(topic);
          other_subscriptions += subs.size();
          own_notice |= topic == "/camera/color/nv12/frame" && subs.size() == 1 &&
            subs.front().node_name() == node_.get_name() &&
            subs.front().node_namespace() == node_.get_namespace();
        }
      }
      const bool own = reader && own_notice && other_subscriptions == 1 &&
        facts["nv12_readers"] == 1 && data.at("stream_active") == true &&
        std::ranges::count(node_.get_node_names(), std::string(node_.get_fully_qualified_name())) == 1 &&
        reader == media_.live_reader();
      facts["gateway_nv12_reader"] = own;
      if (own) {--other_subscriptions;}
      facts["downstream_non_preview_subscriptions"] = other_subscriptions;
      facts["preview_only"] = independent && !other_subscriptions &&
        (own || (facts["nv12_readers"] == 0 && facts["driver_preview_only"] == true));
    }
  }
  const std::lock_guard lock(mutex_);
  group.camera_facts = std::move(facts);
  for (auto & field : group.fields) {
    if (std::string_view(field.key) == "enabled") {
      continue;
    }
    const auto bounds = data.find(std::string(field.key) + "_bounds");
    if (bounds != data.end() && bounds->is_array() && bounds->size() == 2) {
      field.schema["min"] = (*bounds)[0];
      field.schema["max"] = (*bounds)[1];
    } else {
      field.schema.erase("min");
      field.schema.erase("max");
    }
  }
  return effective;
}

std::optional<VehicleParameters::Json> VehicleParameters::read_mola(std::string * token)
{
  const auto response = call(*mola_read_, std::make_shared<MolaRead::Request>());
  if (!response || !mola_write_->service_is_ready()) {
    return std::nullopt;
  }
  const auto doc = YAML::Load(response->parameters);
  const auto module = doc[mola_module];
  if (!module || !module["p1_applied_token"]) {
    return std::nullopt;
  }
  if (token) {
    *token = module["p1_applied_token"].as<std::string>();
  }
  return Json{{"max_icp_iterations", module["p1_effective_iterations"].as<int>()},
    {"decimated_points_map", module["p1_effective_map_points"].as<int>()},
    {"decimated_points_icp", module["p1_effective_icp_points"].as<int>()}};
}

void VehicleParameters::observe(Group & group, Json values)
{
  group.sampled_at = std::chrono::steady_clock::now();
  if (group.effective != values) {
    ++group.revision;
    group.effective = std::move(values);
  }
}

bool VehicleParameters::rollback_nav2(
  const Group & group, const Json & baseline, std::optional<Json> & actual)
{
  actual.reset();
  try {
    auto request = std::make_shared<Set::Request>();
    for (const auto & field : group.fields) {
      request->parameters.push_back(wire_value(field.parameter, field.schema, baseline.at(field.key)));
    }
    const auto restored = call(*group.setter, std::move(request));
    actual = read(group);
    return restored && restored->result.successful && actual && *actual == baseline;
  } catch (const std::exception &) {
    return false;
  }
}

void VehicleParameters::apply(Work work)
{
  auto & group = groups_.at(work.group);
  const bool camera = work.group == "camera_rgb";
  const bool mola = work.group == "mola_gicp";
  Json error = nullptr;
  std::string status = "FAILED";
  std::optional<Json> actual;
  bool sent = false;
  bool acknowledged = false;
  std::string token;
  const auto fail = [&](const char * code, const std::string & message) {
      error = {{"code", code}, {"message", message}};
    };
  bool safe_camera = !camera;
  try {
    if (camera) {
      media_.pause_video(true);
      // Give DDS graph and the producer time to observe the disconnect.
      for (int i = 0; i < 8; ++i) {
        actual = read_camera(group);
        {
          std::lock_guard guard(mutex_);
          safe_camera = actual && group.camera_facts.is_object() &&
            group.camera_facts.at("preview_only") == true &&
            group.camera_facts.at("nv12_readers") == 0;
        }
        if (safe_camera) {break;}
        std::this_thread::sleep_for(50ms);
      }
    } else {
      actual = mola ? read_mola() : read(group);
    }
    bool changed = false;
    if (group.nav2) {
      const std::lock_guard lock(mutex_);
      refresh_nav2();
      changed = group.runtime != work.startup.at("previous") ||
        group.defaults != work.startup.at("defaults");
    }
    if (changed) {
      fail("STALE_REVISION", "The vehicle Nav2 configuration changed after acceptance");
    } else if (!safe_camera) {
      fail("NOT_READY", "RGB dependencies are active or could not be verified");
    } else if (!actual && work.baseline.is_null() && can_stage_() &&
      (!group.nav2 || (!group.getter->service_is_ready() && !group.setter->service_is_ready())))
    {
      if (!work.authorize()) {
        fail("LEASE_EXPIRED", "The original lease is no longer current");
      } else {
        const std::lock_guard lock(mutex_);
        save_startup(work.group, group.nav2 ? work.startup :
          Json{{"request", work.request}, {"values", work.values}, {"confirmed", false}});
        status = "PENDING_START";
      }
    } else if (!actual) {
      fail("NOT_READY", "Parameter node unavailable");
    } else if (*actual != work.baseline) {
      fail("STALE_REVISION", "Target parameters changed after acceptance");
    } else if (!work.authorize()) {
      fail("LEASE_EXPIRED", "The original lease is no longer current");
    } else if (mola) {
      token = work.request.at("token").get<std::string>();
      auto request = std::make_shared<MolaWrite::Request>();
      YAML::Emitter parameters;
      parameters << YAML::BeginMap << YAML::Key << mola_module << YAML::Value << YAML::BeginMap
                 << YAML::Key << "p1_token" << YAML::Value << YAML::DoubleQuoted << token
                 << YAML::Key << "p1_iterations" << YAML::Value << work.values.at("max_icp_iterations").get<int>()
                 << YAML::Key << "p1_map_points" << YAML::Value << work.values.at("decimated_points_map").get<int>()
                 << YAML::Key << "p1_icp_points" << YAML::Value << work.values.at("decimated_points_icp").get<int>()
                 << YAML::EndMap << YAML::EndMap;
      request->parameters = parameters.c_str();
      sent = true;
      const auto result = call(*mola_write_, std::move(request));
      if (result && !result->success) {
        fail("UPSTREAM_FAILED", result->error_message);
      } else {
        std::string applied;
        const auto until = std::chrono::steady_clock::now() + 3s;
        do {
          actual = read_mola(&applied);
          if (actual && applied == token && *actual == work.values) {
            status = "APPLIED";
            break;
          }
          std::this_thread::sleep_for(100ms);
        } while (std::chrono::steady_clock::now() < until);
        if (status != "APPLIED") {
          status = "UNCERTAIN";
          fail("UPSTREAM_UNCONFIRMED", "No LiDAR frame confirmed the requested ICP and sampling budget");
        }
      }
    } else if (camera) {
      auto request = std::make_shared<CameraWrite::Request>();
      token = work.request.at("token").get<std::string>();
      auto values = work.values;
      values["p1_token"] = token;
      request->data = values.dump();
      sent = true;
      const auto result = call(*camera_write_, std::move(request), 7s);
      std::string applied;
      actual = read_camera(group, &applied);
      bool stream_confirmed = false;
      {
        const std::lock_guard lock(mutex_);
        stream_confirmed = group.camera_facts.is_object() &&
          group.camera_facts["stream_active"] == work.values["enabled"];
      }
      if (applied == token && actual && stream_confirmed &&
        confirmed(work.group, work.values, *actual))
      {
        status = "APPLIED";
      } else if (result && !result->success && actual && *actual == work.baseline &&
        !result->message.starts_with("UNCERTAIN:"))
      {
        fail("UPSTREAM_FAILED", result->message);
      } else {
        status = "UNCERTAIN";
        fail("UPSTREAM_UNCONFIRMED", "Camera stream or device values could not be confirmed");
      }
    } else {
      auto request = std::make_shared<Set::Request>();
      for (const auto & field : group.fields) {
        request->parameters.push_back(wire_value(field.parameter, field.schema, work.values.at(field.key)));
      }
      sent = true;
      const auto result = call(*group.setter, std::move(request));
      acknowledged = result && result->result.successful;
      actual = read(group);
      if (result && !result->result.successful) {
        fail("INVALID_ARGUMENT", result->result.reason);
      } else if (result && actual && *actual == work.values) {
        if (group.nav2) {
          work.startup["confirmed"] = true;
          try {
            const std::lock_guard lock(mutex_);
            save_startup(work.group, work.startup);
            group.startup_reported = true;
            status = "APPLIED";
          } catch (const std::exception &) {
            // Never acknowledge a live-only change as a durable save.
            acknowledged = false;
            if (rollback_nav2(group, work.baseline, actual)) {
              fail("STORAGE_FAILED", "Startup write failed; previous controller values restored");
            } else {
              status = "UNCERTAIN";
              fail("UPSTREAM_UNCONFIRMED", "Could not confirm rollback after startup write failed");
            }
          }
        } else {
          status = "APPLIED";
        }
      } else {
        status = "UNCERTAIN";
        fail("UPSTREAM_UNCONFIRMED", "Parameter write or effective values could not be confirmed");
      }
    }
  } catch (const std::exception &) {
    status = sent ? "UNCERTAIN" : "FAILED";
    fail("UPSTREAM_FAILED", "Parameter operation failed in the target dependency");
  }
  if (camera) {media_.pause_video(false);}
  Json result;
  {
    const std::lock_guard lock(mutex_);
    observe(group, actual.value_or(Json(nullptr)));
    if (status == "UNCERTAIN") {
      group.uncertain = Confirmation{work.values, std::move(token), acknowledged, work.complete,
        std::move(work.startup), std::move(work.baseline)};
    }
    result = describe(group);
  }
  result["status"] = status;
  result["error"] = std::move(error);
  work.complete(std::move(result));
  {
    const std::lock_guard lock(mutex_);
    group.busy = false;
  }
}

void VehicleParameters::run(std::stop_token stop)
{
  while (!stop.stop_requested()) {
    for (auto & [key, group] : groups_) {
      if (stop.stop_requested()) {
        continue;
      }
      std::optional<Json> actual;
      std::string token;
      try {
        actual = key == "camera_rgb" ? read_camera(group, &token) :
          key == "mola_gicp" ? read_mola(&token) : read(group);
      } catch (const std::exception &) {
        RCLCPP_WARN(node_.get_logger(), "Cannot read parameter group %s", key.c_str());
      }
      Complete complete;
      Json result;
      Json startup_request;
      Json startup_result;
      {
        std::unique_lock lock(mutex_);
        if (group.nav2 && !group.startup.is_null() && !group.startup_reported) {refresh_nav2();}
        observe(group, actual.value_or(Json(nullptr)));
        if (actual && !group.startup.is_null() && !group.startup.value("confirmed", false) &&
          *actual == startup_values(group) && (key != "mola_gicp" || token == "startup"))
        {
          auto consumed = group.startup;
          consumed["confirmed"] = true;
          try {
            if (group.nav2) {
              group.startup = consumed;
              ++group.revision;
            } else {
              save_startup(key, consumed);
            }
          } catch (const std::exception &) {
            RCLCPP_ERROR(node_.get_logger(), "Could not persist startup confirmation for %s", key.c_str());
          }
        }
        if (!group.startup.is_null() && group.startup.value("confirmed", false) &&
          !group.startup_reported && !group.defaults.is_null())
        {
          startup_request = group.startup.at("request");
          startup_result = describe(group);
          startup_result["effective_values"] = startup_values(group);
          startup_result["status"] = "APPLIED";
          startup_result["error"] = nullptr;
        }
        const auto & old = group.uncertain;
        if (actual && old && (old->token.empty() ? old->acknowledged : token == old->token) &&
          confirmed(key, old->values, *actual) && (key != "camera_rgb" ||
          (group.camera_facts.is_object() && group.camera_facts["stream_active"] == old->values.at("enabled"))))
        {
          bool rolled_back = false;
          if (group.nav2) {
            auto item = old->startup;
            item["confirmed"] = true;
            try {
              save_startup(key, item);
              group.startup_reported = true;
            } catch (const std::exception &) {
              // Never retry a stale file write over a subsequent manual edit.
              group.uncertain->acknowledged = false;
              lock.unlock();
              rolled_back = rollback_nav2(group, old->baseline, actual);
              lock.lock();
              observe(group, actual.value_or(Json(nullptr)));
              if (!rolled_back) {continue;}
            }
          }
          complete = std::move(group.uncertain->complete);
          group.uncertain.reset();
          ++group.revision;
          result = describe(group);
          result["status"] = rolled_back ? "FAILED" : "APPLIED";
          result["error"] = rolled_back ?
            Json{{"code", "STORAGE_FAILED"}, {"message", "Save failed; previous controller values restored"}} :
            Json(nullptr);
        }
      }
      if (complete) {
        complete(std::move(result));
      }
      if (!startup_request.is_null() && confirm_startup_(key, startup_request, std::move(startup_result))) {
        const std::lock_guard lock(mutex_);
        group.startup_reported = true;
      }
    }
    std::unique_lock lock(mutex_);
    wake_.wait_for(lock, stop, 1s, [this] {return !work_.empty();});
    while (!stop.stop_requested() && !work_.empty()) {
      auto work = std::move(work_.front());
      work_.pop_front();
      lock.unlock();
      apply(std::move(work));
      lock.lock();
    }
  }
}
}
