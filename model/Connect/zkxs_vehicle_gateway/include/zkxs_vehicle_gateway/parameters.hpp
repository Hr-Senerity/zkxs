#pragma once

#include <chrono>
#include <condition_variable>
#include <deque>
#include <filesystem>
#include <functional>
#include <map>
#include <mutex>
#include <optional>
#include <thread>
#include <vector>

#include <nlohmann/json.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rcl_interfaces/srv/get_parameters.hpp>
#include <rcl_interfaces/srv/set_parameters_atomically.hpp>
#include <orbbec_camera_msgs/srv/get_string.hpp>
#include <orbbec_camera_msgs/srv/set_string.hpp>
#include <mola_msgs/srv/mola_runtime_param_get.hpp>
#include <mola_msgs/srv/mola_runtime_param_set.hpp>

namespace zkxs_vehicle_gateway
{
class VehicleMedia;
class VehicleParameters
{
public:
  using Json = nlohmann::json;
  using Authorize = std::function<bool()>;
  using Complete = std::function<void(Json)>;
  using Record = std::function<void(const Json &)>;
  using ConfirmStartup = std::function<bool(const std::string &, const Json &, Json)>;

  VehicleParameters(rclcpp::Node & node, const VehicleMedia & media,
    std::filesystem::path startup_file, Authorize can_stage, ConfirmStartup confirm_startup);
  ~VehicleParameters();
  std::optional<Json> view(const std::string & group) const;
  std::optional<Json> startup_result(const std::string & group, const std::string & request) const;
  std::string submit(
    const std::string & group, const Json & request, const std::string & revision, const Json & values,
    Authorize authorize, Record record, Complete complete);

private:
  using Get = rcl_interfaces::srv::GetParameters;
  using Set = rcl_interfaces::srv::SetParametersAtomically;
  using CameraRead = orbbec_camera_msgs::srv::GetString;
  using CameraWrite = orbbec_camera_msgs::srv::SetString;
  using MolaRead = mola_msgs::srv::MolaRuntimeParamGet;
  using MolaWrite = mola_msgs::srv::MolaRuntimeParamSet;
  struct Field
  {
    const char * key;
    const char * parameter;
    Json schema;
  };
  struct Confirmation
  {
    Json values;
    std::string token;
    bool acknowledged;
    Complete complete;
  };
  struct Group
  {
    std::vector<Field> fields;
    std::uint64_t revision{1};
    Json effective = nullptr;
    Json defaults = nullptr;
    Json startup = nullptr;
    bool startup_reported{false};
    std::chrono::steady_clock::time_point sampled_at{};
    std::optional<Confirmation> uncertain;
    bool busy{false};
    Get::Request::SharedPtr read;
    rclcpp::Client<Get>::SharedPtr getter;
    rclcpp::Client<Set>::SharedPtr setter;
    std::map<std::string, std::string> required_parameters;
    Json camera_facts = nullptr;
  };
  struct Work
  {
    std::string group;
    Json request;
    Json values;
    Json baseline;
    Authorize authorize;
    Complete complete;
  };
  void add(std::string group, std::vector<Field> fields, const std::string & node = {},
    std::map<std::string, std::string> required_parameters = {});
  void run(std::stop_token stop);
  void apply(Work work);
  std::optional<Json> read(const Group & group);
  std::optional<Json> read_camera(Group & group, std::string * token = nullptr);
  std::optional<Json> read_mola(std::string * token = nullptr);
  Json describe(const Group & group) const;
  void observe(Group & group, Json values);
  void save_startup(const std::string & key, const Json & item);

  rclcpp::Node & node_;
  const VehicleMedia & media_;
  const std::filesystem::path startup_file_;
  const Authorize can_stage_;
  const ConfirmStartup confirm_startup_;
  std::map<std::string, Group> groups_;
  mutable std::mutex mutex_;
  std::condition_variable_any wake_;
  std::deque<Work> work_;
  rclcpp::Client<CameraRead>::SharedPtr camera_read_;
  rclcpp::Client<CameraWrite>::SharedPtr camera_write_;
  rclcpp::Client<MolaRead>::SharedPtr mola_read_;
  rclcpp::Client<MolaWrite>::SharedPtr mola_write_;
  std::jthread worker_;
};
}
