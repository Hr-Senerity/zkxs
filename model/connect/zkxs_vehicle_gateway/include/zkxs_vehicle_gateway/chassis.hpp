#pragma once

#include <cmath>
#include <cstdint>
#include <string_view>

namespace zkxs_vehicle_gateway::chassis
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

// Mechanical reconfiguration needs a separate positive readiness handshake.
// No such SDK is integrated. Never advertise it just from a type string.
template<class Modes>
uint8_t supported(std::string_view type, const Modes & modes)
{
  const auto allowed = type == "tracked" || type == "differential_drive" ? bit(steering) | bit(pivot) :
    type == "ackermann" ? bit(steering) :
    type == "omnidirectional" ? bit(steering) | bit(crab) | bit(pivot) : 0;
  uint8_t seen = 0;
  for (const auto & mode : modes) {
    const auto flag = bit(mode_id(mode));
    if (!(allowed & flag) || (seen & flag)) {return 0;}
    seen |= flag;
  }
  return seen;
}

template<class Drive>
uint8_t available(const Drive & drive)
{
  if (!drive.driver_instance || (drive.board_feedback && (!drive.board_online || !drive.state_fresh))) {
    return 0;
  }
  return supported(drive.chassis_type, drive.control_modes);
}

inline bool valid(uint8_t mode, double x, double y, double yaw, uint8_t modes)
{
  if (!(modes & bit(mode))) {return false;}
  if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(yaw)) {return false;}
  if (mode == steering) {return y == 0 && ((modes & bit(pivot)) || x != 0 || yaw == 0);}
  if (mode == crab) {return yaw == 0;}
  return mode == pivot && x == 0 && y == 0;
}
}  // namespace zkxs_vehicle_gateway::chassis
