#pragma once

#include <chrono>
#include <filesystem>
#include <map>
#include <string>

#include "zkxs_task_executor/msg/task_status.hpp"
#include "zkxs_task_executor/srv/mutate_task.hpp"

namespace zkxs_task_executor
{
struct RequestRecord
{
  std::string fingerprint;
  srv::MutateTask::Response response;
  int64_t created_s;
};

class Journal
{
public:
  explicit Journal(std::filesystem::path file);
  ~Journal();
  Journal(const Journal &) = delete;
  Journal & operator=(const Journal &) = delete;
  void save() const;
  void prune();

  std::map<std::string, msg::TaskStatus> tasks;
  std::map<std::string, RequestRecord> requests;
  std::string latest_id;

private:
  void load();
  std::filesystem::path path_;
  int lock_{-1};
};
}
