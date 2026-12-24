#pragma once

#include "livox_sdk/connection.hpp"
#include "livox_sdk/conversion.hpp"

#include <chrono>
#include <functional>

namespace livox {
struct Outputs {
  std::function<std::int64_t()> now;
  std::function<void(Cloud::UniquePtr)> points;
  std::function<void(Imu::UniquePtr)> imu;
};

enum class Health { waiting, ready, stale };
Health check_streams(std::int64_t now_ms, std::int64_t start_ms,
                     std::int64_t points_ms, std::int64_t imu_ms);

class Session {
public:
  Session(const Config &config, const DiscoveryResult &discovery, Outputs outputs);
  ~Session();
  Session(const Session &) = delete;
  Session &operator=(const Session &) = delete;
  Health health() const;

  Connection link;
  std::atomic<std::uint64_t> clouds{}, samples{}, discarded{};
  std::atomic<int> time_type{-1};

private:
  static void identified(std::uint32_t handle, const LivoxLidarInfo *info, void *context);
  static void configured(livox_status status, std::uint32_t handle,
                         LivoxLidarAsyncControlResponse *result, void *context);
  static void packet(std::uint32_t handle, std::uint8_t type,
                     LivoxLidarEthernetPacket *p, void *context);
  Outputs outputs_;
  Converter converter_;
  std::int64_t start_ms_;
  std::atomic<std::int64_t> points_ms_{}, imu_ms_{};
  std::atomic<unsigned> acknowledged_{};
  std::atomic<const char *> fault_{};
  std::atomic<bool> stopping_{};
};

}  // namespace livox
