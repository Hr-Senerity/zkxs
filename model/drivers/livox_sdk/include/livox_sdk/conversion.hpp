#pragma once

#include <livox_lidar_def.h>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

#include <cstdint>
#include <optional>
#include <span>
#include <string>

namespace livox {

using Cloud = sensor_msgs::msg::PointCloud2;
using Imu = sensor_msgs::msg::Imu;

bool valid_datagram(std::uint16_t source_port, std::span<const std::uint8_t> bytes);

// One converter per verified connection, called serially on the SDK data thread.
class Converter {
public:
  explicit Converter(std::string frame);
  Cloud::UniquePtr points(const LivoxLidarEthernetPacket &packet, std::int64_t receipt);
  Imu::UniquePtr imu(const LivoxLidarEthernetPacket &packet, std::int64_t receipt);
  std::uint64_t discarded() const;
  int time_type() const;

private:
  std::optional<std::int64_t> stamp(const LivoxLidarEthernetPacket &packet,
                                    std::int64_t receipt, std::int64_t &previous);
  std::string frame_;
  int time_type_{-1};
  std::int64_t offset_{}, best_offset_{}, window_end_{};
  std::int64_t previous_imu_{}, previous_point_{}, frame_start_{};
  std::uint64_t discarded_{};
  Cloud::UniquePtr cloud_;
};

}  // namespace livox
