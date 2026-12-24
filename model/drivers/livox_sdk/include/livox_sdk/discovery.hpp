#pragma once

#include <array>
#include <cstdint>
#include <optional>
#include <span>
#include <stop_token>
#include <string>
#include <vector>

namespace livox {
struct Device {
  std::string ip;
  std::string serial;
  std::uint8_t type{};
};

struct DiscoveryResult {
  std::optional<Device> device;
  std::string reason;
  std::string interface;
};

// Validates the ACK itself. The caller must also check the UDP peer and ingress interface.
std::optional<Device> decode_detection(std::span<const std::uint8_t> datagram);

DiscoveryResult discover(const std::string &host_ip, const std::string &serial,
                         std::stop_token stop, const std::string &host_interface = {});

// One probe and all replies in its window. Addresses and ports are in host byte order.
class DiscoveryWindow {
public:
  DiscoveryWindow(std::uint32_t host, unsigned ifindex, std::uint16_t sequence);
  std::array<std::uint8_t, 24> request() const;
  void observe(std::span<const std::uint8_t> datagram, std::uint32_t source, std::uint16_t port,
               unsigned ifindex);
  DiscoveryResult select(const std::string &serial) const;

private:
  std::uint32_t host_;
  unsigned ifindex_;
  std::uint16_t sequence_;
  std::vector<Device> devices_;
  std::string conflict_;
  std::string rejected_;
};
}  // namespace livox
