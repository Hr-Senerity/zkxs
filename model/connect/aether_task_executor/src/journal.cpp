#include "aether_task_executor/journal.hpp"
#include "aether_task_executor/msg/legacy_mutate_reply.hpp"
#include "aether_task_executor/msg/ordered_mutate_reply.hpp"
#include "aether_task_executor/msg/route_mutate_reply.hpp"

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <cstring>
#include <fcntl.h>
#include <fstream>
#include <stdexcept>
#include <system_error>
#include <sys/file.h>
#include <unistd.h>

#include <nlohmann/json.hpp>
#include "rclcpp/serialization.hpp"
#include "rclcpp/serialized_message.hpp"

namespace aether_task_executor
{
namespace fs = std::filesystem;
using Json = nlohmann::json;

namespace
{
template<class Message>
Json encode(const Message & msg)
{
  rclcpp::SerializedMessage data;
  rclcpp::Serialization<Message>().serialize_message(&msg, &data);
  const auto & raw = data.get_rcl_serialized_message();
  return Json::binary(std::vector<uint8_t>(raw.buffer, raw.buffer + raw.buffer_length));
}

template<class Message>
Message decode(const Json & value)
{
  const auto & bytes = value.get_binary();
  rclcpp::SerializedMessage data(bytes.size());
  auto & raw = data.get_rcl_serialized_message();
  std::memcpy(raw.buffer, bytes.data(), bytes.size());
  raw.buffer_length = bytes.size();
  Message message;
  rclcpp::Serialization<Message>().deserialize_message(&data, &message);
  return message;
}

template<class Previous>
msg::TaskStatus upgrade(const Previous & previous)
{
  msg::TaskStatus task;
  task.vehicle_id = previous.vehicle_id;
  task.task_id = previous.task_id;
  task.revision = previous.revision;
  task.execution_epoch = previous.execution_epoch;
  task.status = previous.status;
  task.binding = previous.binding;
  task.x_m = previous.x_m;
  task.y_m = previous.y_m;
  task.yaw_rad = previous.yaw_rad;
  task.updated_at = previous.updated_at;
  task.has_feedback = previous.has_feedback;
  task.feedback_seq = previous.feedback_seq;
  task.feedback_at = previous.feedback_at;
  task.distance_remaining_m = previous.distance_remaining_m;
  task.eta_s = previous.eta_s;
  task.recoveries = previous.recoveries;
  task.reason = previous.reason;
  task.nav2_error_code = previous.nav2_error_code;
  task.nav2_error_message = previous.nav2_error_message;
  if constexpr (requires { previous.goals; }) {
    task.goals = previous.goals;
    task.next_goal_index = previous.next_goal_index;
    task.remaining_poses = previous.remaining_poses;
  }
  if constexpr (requires { previous.path; }) {
    task.path = previous.path;
    task.path_segment = previous.path_segment;
    task.path_fraction = previous.path_fraction;
    task.controller_speed_mps = previous.controller_speed_mps;
  }
  return task;
}

void synced(const fs::path & path, int flags)
{
  const int fd = open(path.c_str(), O_RDONLY | O_CLOEXEC | O_NOFOLLOW | flags);
  if (fd < 0) {
    throw std::system_error(errno, std::generic_category(), "open " + path.string());
  }
  const int rc = fsync(fd);
  const auto error = errno;
  close(fd);
  if (rc < 0) {
    throw std::system_error(error, std::generic_category(), "fsync " + path.string());
  }
}
}

Journal::Journal(fs::path file)
: path_(std::move(file))
{
  if (!path_.is_absolute() || path_.filename().empty()) {
    throw std::invalid_argument("state_file must be an absolute file path");
  }
  fs::create_directories(path_.parent_path());
  lock_ = open((path_.string() + ".lock").c_str(), O_CREAT | O_RDWR | O_NOFOLLOW | O_CLOEXEC, 0600);
  if (lock_ < 0) {
    throw std::system_error(errno, std::generic_category(), "open task journal lock");
  }
  try {
    if (flock(lock_, LOCK_EX | LOCK_NB) != 0) {
      throw std::system_error(errno, std::generic_category(), "lock task journal");
    }
    load();
  } catch (...) {
    close(lock_);
    throw;
  }
}

Journal::~Journal()
{
  close(lock_);
}

void Journal::load()
{
  if (!fs::exists(path_)) {
    return;
  }
  if (!fs::is_regular_file(path_) || fs::is_symlink(path_) ||
    fs::file_size(path_) > 32 * 1024 * 1024)
  {
    throw std::runtime_error("Invalid task journal path or size");
  }
  std::ifstream input(path_, std::ios::binary);
  const auto data = Json::from_cbor(input);
  const auto schema = data.at("schema").get<int>();
  if (schema < 1 || schema > 4) {
    throw std::runtime_error("Unsupported task journal schema");
  }
  navigation_boot = data.value("navigation_boot", std::string{});
  navigation_namespace = data.value("navigation_namespace", std::string{});
  navigation_group = data.value("navigation_group", 0);
  authorization_floor = data.value("authorization_floor", uint64_t{});
  latest_id = data.at("latest_id").get<std::string>();
  for (const auto & [id, value] : data.at("tasks").items()) {
    tasks.emplace(id, schema == 1 ? upgrade(decode<msg::LegacyTaskStatus>(value)) :
      schema == 2 ? upgrade(decode<msg::OrderedTaskStatus>(value)) :
      schema == 3 ? upgrade(decode<msg::RouteTaskStatus>(value)) : decode<msg::TaskStatus>(value));
  }
  for (const auto & [key, value] : data.at("requests").items()) {
    srv::MutateTask::Response response;
    if (schema == 1) {
      const auto previous = decode<msg::LegacyMutateReply>(value.at("response"));
      response.accepted = previous.accepted;
      response.error_code = previous.error_code;
      response.task = upgrade(previous.task);
    } else if (schema == 2) {
      const auto previous = decode<msg::OrderedMutateReply>(value.at("response"));
      response.accepted = previous.accepted;
      response.error_code = previous.error_code;
      response.task = upgrade(previous.task);
    } else if (schema == 3) {
      const auto previous = decode<msg::RouteMutateReply>(value.at("response"));
      response.accepted = previous.accepted;
      response.error_code = previous.error_code;
      response.task = upgrade(previous.task);
    } else {
      response = decode<srv::MutateTask::Response>(value.at("response"));
    }
    requests.emplace(key, RequestRecord{value.at("fingerprint").get<std::string>(),
        std::move(response), value.at("created_s")});
  }
  if ((!latest_id.empty() && !tasks.contains(latest_id)) ||
    tasks.size() > 4096 || requests.size() > 4096 ||
    std::ranges::any_of(tasks, [](const auto & entry) {
      const auto & task = entry.second;
      if (!task.path.empty() && (task.path.size() < 2 || !task.goals.empty() ||
        static_cast<std::size_t>(task.path_segment) >= task.path.size() - 1 ||
        !std::isfinite(task.path_fraction) || task.path_fraction < 0 || task.path_fraction > 1))
      {
        return true;
      }
      return task.goals.empty() ? task.next_goal_index != 0 :
             task.goals.size() < 2 || task.next_goal_index >= task.goals.size();
    }))
  {
    throw std::runtime_error("Invalid task journal contents");
  }
}

void Journal::save() const
{
  auto task_data = Json::object();
  auto request_data = Json::object();
  for (const auto & [id, task] : tasks) {
    task_data[id] = encode(task);
  }
  for (const auto & [key, entry] : requests) {
    request_data[key] = {{"fingerprint", entry.fingerprint}, {"response", encode(entry.response)},
      {"created_s", entry.created_s}};
  }
  const auto bytes = Json::to_cbor(Json{{"schema", 4}, {"latest_id", latest_id},
        {"navigation_boot", navigation_boot}, {"navigation_namespace", navigation_namespace},
        {"navigation_group", navigation_group}, {"authorization_floor", authorization_floor},
        {"tasks", task_data}, {"requests", request_data}});
  if (bytes.size() > 32 * 1024 * 1024) {
    throw std::runtime_error("Task journal exceeds its storage limit");
  }

  // Create private staging in the same directory, then replace the journal atomically.
  auto temporary = path_.string() + ".pending-XXXXXX";
  const int fd = mkstemp(temporary.data());
  if (fd < 0) {
    throw std::system_error(errno, std::generic_category(), "create task journal staging file");
  }
  close(fd);
  try {
    std::ofstream output;
    output.exceptions(std::ios::failbit | std::ios::badbit);
    output.open(temporary, std::ios::binary);
    output.write(reinterpret_cast<const char *>(bytes.data()), bytes.size());
    output.close();
    synced(temporary, 0);
    fs::rename(temporary, path_);
    synced(path_.parent_path(), O_DIRECTORY);
  } catch (...) {
    std::error_code error;
    fs::remove(temporary, error);
    throw;
  }
}

void Journal::prune()
{
  const auto cutoff = std::chrono::duration_cast<std::chrono::seconds>(
    std::chrono::system_clock::now().time_since_epoch()).count() - 86400;
  std::erase_if(requests, [cutoff](const auto & entry) {return entry.second.created_s < cutoff;});
  std::map<std::string, bool> retained;
  for (const auto & [key, entry] : requests) {
    retained[entry.response.task.task_id] = true;
  }
  std::erase_if(tasks, [this, &retained](const auto & entry) {
      return entry.first != latest_id && !retained.contains(entry.first);
    });
}
}
