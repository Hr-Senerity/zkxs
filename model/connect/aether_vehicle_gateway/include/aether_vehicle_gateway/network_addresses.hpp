#pragma once

#include <string>
#include <vector>

namespace aether_vehicle_gateway
{
struct InterfaceAddress
{
  unsigned index;
  std::string address;
};

// An empty allowlist admits all ready physical Ethernet and Wi-Fi interfaces.
std::vector<InterfaceAddress> ready_ipv4(
  const std::vector<std::string> & allowlist, bool physical_only);
int open_address_monitor();
}
