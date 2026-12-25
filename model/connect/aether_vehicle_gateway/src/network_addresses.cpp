#include "aether_vehicle_gateway/network_addresses.hpp"

#include <algorithm>
#include <cerrno>
#include <cstdint>
#include <cstdio>
#include <filesystem>
#include <memory>
#include <system_error>

#include <arpa/inet.h>
#include <ifaddrs.h>
#include <linux/rtnetlink.h>
#include <net/if.h>
#include <net/if_arp.h>
#include <sys/socket.h>
#include <unistd.h>

namespace aether_vehicle_gateway
{
namespace
{
bool rejected_ipv4(uint32_t address)
{
  return address == 0 || (address >> 24) == 127 || (address >> 16) == 0xa9fe ||
         (address >> 28) >= 14;
}
}

std::vector<InterfaceAddress> ready_ipv4(
  const std::vector<std::string> & allowlist, bool physical_only)
{
  ifaddrs * entries = nullptr;
  if (getifaddrs(&entries) != 0) {
    throw std::system_error(errno, std::generic_category(), "getifaddrs");
  }
  std::unique_ptr<ifaddrs, decltype(&freeifaddrs)> guard(entries, freeifaddrs);
  std::vector<InterfaceAddress> result;
  for (const ifaddrs * entry = entries; entry; entry = entry->ifa_next) {
    constexpr unsigned ready = IFF_UP | IFF_RUNNING;
    if (!entry->ifa_addr || entry->ifa_addr->sa_family != AF_INET ||
      (entry->ifa_flags & ready) != ready || (entry->ifa_flags & IFF_LOOPBACK))
    {
      continue;
    }
    const std::string name(entry->ifa_name);
    if (!allowlist.empty() && std::ranges::find(allowlist, name) == allowlist.end()) {
      continue;
    }
    const auto sysfs = std::filesystem::path("/sys/class/net") / name;
    std::error_code ec;
    if (physical_only) {
      const auto device = std::filesystem::canonical(sysfs / "device", ec);
      if (ec || device.string().starts_with("/sys/devices/virtual/") ||
        device.filename() == "gadget")
      {
        continue;
      }
      // A physical device with a non-Ethernet link type is outside automatic scope.
      FILE * type = std::fopen((sysfs / "type").c_str(), "r");
      if (!type) {
        continue;
      }
      int link_type = 0;
      const bool ethernet = std::fscanf(type, "%d", &link_type) == 1 && link_type == ARPHRD_ETHER;
      std::fclose(type);
      if (!ethernet) {
        continue;
      }
    }
    const auto & ip = reinterpret_cast<const sockaddr_in *>(entry->ifa_addr)->sin_addr;
    char text[INET_ADDRSTRLEN]{};
    const auto index = if_nametoindex(entry->ifa_name);
    if (index && (!physical_only || !rejected_ipv4(ntohl(ip.s_addr))) &&
      inet_ntop(AF_INET, &ip, text, sizeof(text)))
    {
      result.push_back({index, text});
    }
  }
  return result;
}

int open_address_monitor()
{
  const int fd = socket(AF_NETLINK, SOCK_RAW | SOCK_NONBLOCK | SOCK_CLOEXEC, NETLINK_ROUTE);
  if (fd < 0) {
    return -1;
  }
  sockaddr_nl address{};
  address.nl_family = AF_NETLINK;
  address.nl_groups = RTMGRP_LINK | RTMGRP_IPV4_IFADDR;
  if (bind(fd, reinterpret_cast<sockaddr *>(&address), sizeof(address)) == 0) {
    return fd;
  }
  close(fd);
  return -1;
}
}
