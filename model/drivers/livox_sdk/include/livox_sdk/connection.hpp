#pragma once

#include "livox_sdk/discovery.hpp"

#include <atomic>
#include <cstdint>
#include <string>

namespace livox {

struct Config {
  std::string host_ip;
  std::string serial;
  std::string frame;
};

Config load_config(const std::string &path);
std::string sdk_config(const Config &config, const Device &device);

// SDK2 uses a process-wide singleton. Only one scope may own its sockets and
// callbacks. The scope must outlive LivoxLidarSdkUninit() and its worker joins.
class Connection {
public:
  Connection(const Config &config, const DiscoveryResult &result);
  ~Connection();
  Connection(const Connection &) = delete;
  Connection &operator=(const Connection &) = delete;
  bool accept(std::uint32_t source, std::uint16_t port, std::span<const std::uint8_t> bytes);
  bool bind_to_device(int fd) const;
  const Device device;
  const std::string interface;
  const std::uint32_t handle;
  std::atomic<bool> conflict{};
  std::atomic<std::uint64_t> rejected{};
  std::atomic<int> work_state{-1};
  std::atomic<int> device_status{-1};

private:
  const bool pinned_;
};

}  // namespace livox
