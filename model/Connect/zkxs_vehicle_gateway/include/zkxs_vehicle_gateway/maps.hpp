#pragma once

#include <memory>
#include <nlohmann/json.hpp>

#include "zkxs_vehicle_gateway/ros_adapter.hpp"

namespace zkxs_vehicle_gateway
{
using Json = nlohmann::json;

class VehicleMaps
{
public:
  using Grid = nav_msgs::msg::OccupancyGrid;
  explicit VehicleMaps(RosAdapter & ros);
  ~VehicleMaps();

  bool enabled() const;
  bool busy() const;
  std::string mode() const;
  RosAdapter::Ready readiness();
  Json list() const;
  Grid::ConstSharedPtr grid() const;
  Json preview();
  void start(Json job);
  Json job() const;

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

Json binding_json(const RosAdapter::Binding & binding);
}
