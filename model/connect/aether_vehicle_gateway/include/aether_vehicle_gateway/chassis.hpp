#pragma once

#include <cstdint>
#include <string_view>

namespace aether_vehicle_gateway::chassis
{
constexpr uint8_t steering = 0, crab = 1, pivot = 2, unknown = 255;
constexpr uint8_t mode_id(std::string_view mode)
{
  return mode == "steering" ? steering : mode == "pivot" ? pivot : mode == "crab" ? crab : unknown;
}

constexpr uint8_t bit(uint8_t mode)
{
  return mode <= pivot ? static_cast<uint8_t>(1U << mode) : 0;
}

// Validate the wire vocabulary, never derive modes from a chassis name.
template<class Modes>
uint8_t supported(const Modes & modes)
{
  uint8_t seen = 0;
  for (const auto & mode : modes) {
    const auto flag = bit(mode_id(mode));
    if (!flag || (seen & flag)) {return 0;}
    seen |= flag;
  }
  return seen;
}

template<class Drive>
bool identified(const Drive & drive)
{
  return drive.driver_instance && drive.board_feedback && drive.board_online && drive.state_fresh &&
         drive.chassis_type.find_first_not_of(" \t\r\n") != std::string_view::npos;
}

template<class Drive>
uint8_t available(const Drive & drive)
{
  return identified(drive) ? supported(drive.control_modes) : 0;
}
}  // namespace aether_vehicle_gateway::chassis
