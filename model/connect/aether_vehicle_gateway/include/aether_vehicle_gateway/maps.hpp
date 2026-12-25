#pragma once

#include <memory>
#include <nlohmann/json.hpp>
#include <aether_task_executor/srv/begin_map_job.hpp>

#include "aether_vehicle_gateway/ros_adapter.hpp"

namespace aether_vehicle_gateway
{
using Json = nlohmann::json;

class VehicleMaps
{
public:
  using Begin = aether_task_executor::srv::BeginMapJob;
  using Grid = nav_msgs::msg::OccupancyGrid;
  explicit VehicleMaps(RosAdapter & ros);
  ~VehicleMaps();

  bool enabled() const;
  bool transfer_enabled() const;
  bool mode_control() const;
  std::string export_version(const std::string & map_id, const std::string & version) const;
  bool import_version(const std::string & map_id, const std::string & version,
    std::string_view body) const;
  bool busy() const;
  std::string mode() const;
  std::optional<std::string> fresh_mode() const;
  struct ArchiveEvidence
  {
    std::string digest;
    bool revoked{};
  };
  ArchiveEvidence archive_evidence(const RosAdapter::Binding & binding) const;
  Json list() const;
  Json archived_preview(const std::string & id, const std::string & version) const;
  Json preview(std::string_view after_revision = {}, bool rate_limit = false);
  // Changes across an ownership or availability boundary, including same-map reloads.
  std::uint64_t preview_generation() const;
  std::shared_ptr<Begin::Response> start(const Begin::Request & request);
  bool ready() const;
  Json job() const;

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

Json binding_json(const RosAdapter::Binding & binding);
}
