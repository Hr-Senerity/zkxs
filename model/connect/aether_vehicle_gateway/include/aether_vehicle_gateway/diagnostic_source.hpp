#pragma once

#include <string>

#include <diagnostic_msgs/msg/diagnostic_status.hpp>

namespace aether_vehicle_gateway
{
struct DiagnosticSource
{
  std::string name;
  std::string hardware_id;

  bool matches(const diagnostic_msgs::msg::DiagnosticStatus & status) const
  {
    // Missing identifiers disable this source. Never treat them as wildcards.
    return name == status.name && hardware_id == status.hardware_id &&
           name.find_first_not_of(" \t\r\n") != std::string::npos &&
           hardware_id.find_first_not_of(" \t\r\n") != std::string::npos;
  }
};
}
