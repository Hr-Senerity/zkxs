#pragma once

#include <memory>
#include <nlohmann/json.hpp>
#include <zkxs_task_executor/srv/begin_map_job.hpp>

#include "zkxs_vehicle_gateway/ros_adapter.hpp"

namespace zkxs_vehicle_gateway
{
using Json = nlohmann::json;

class VehicleMaps
{
public:
  using Begin = zkxs_task_executor::srv::BeginMapJob;
  using Grid = nav_msgs::msg::OccupancyGrid;
  explicit VehicleMaps(RosAdapter & ros);
  ~VehicleMaps();

  bool enabled() const;
  bool busy() const;
  std::string mode() const;
  Json list() const;
  Json preview();
  std::shared_ptr<Begin::Response> start(const Begin::Request & request);
  bool ready() const;
  Json job() const;

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

Json binding_json(const RosAdapter::Binding & binding);
}
