#pragma once

#include <nlohmann/json.hpp>

#include <stdexcept>
#include <string>
#include <utility>

namespace aether_vehicle_gateway
{
// Startup metadata only. The launch configuration owns compatibility checks;
// neither the advertised capabilities nor authorization depend on these labels.
template<typename Read>
void add_hardware(nlohmann::json & state, Read read)
{
  constexpr const char * keys[] = {
    "vehicle_type", "lidar_model", "imu_model", "camera_model", "compute_model"};
  auto selection = nlohmann::json::object();
  for (const auto * key : keys) {
    const auto name = std::string("hardware.") + key;
    const auto value = read(name);
    if (value.empty()) {
      continue;
    }
    if (value.size() > 64 ||
      value.find_first_not_of("abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789_.-") !=
      std::string::npos)
    {
      throw std::invalid_argument("Invalid model identifier: " + name);
    }
    selection[key] = value;
  }
  if (selection.empty()) {
    return;
  }
  for (const auto * key : keys) {
    if (!selection.contains(key)) {
      throw std::invalid_argument(std::string("Incomplete hardware selection: missing hardware.") + key);
    }
  }
  state["hardware"] = std::move(selection);
}
}  // namespace aether_vehicle_gateway
