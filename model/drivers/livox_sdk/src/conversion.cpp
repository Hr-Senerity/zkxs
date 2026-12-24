#include "livox_sdk/conversion.hpp"

#include <rclcpp/time.hpp>

#include <algorithm>
#include <bit>
#include <cmath>
#include <cstring>
#include <stdexcept>
#include <utility>

namespace livox {
namespace {
static_assert(std::endian::native == std::endian::little);
constexpr std::size_t header_size = offsetof(LivoxLidarEthernetPacket, data);
constexpr std::int64_t frame_period = 100'000'000;
constexpr std::int64_t second = 1'000'000'000;
constexpr std::int64_t max_stamp = INT32_MAX * second;
constexpr double gravity = 9.80665;

template<class T>
T read(const std::uint8_t *src) {
  T value;
  std::memcpy(&value, src, sizeof(value));
  return value;
}

template<class T>
void write(std::uint8_t *dst, T value) {
  std::memcpy(dst, &value, sizeof(value));
}

Cloud::UniquePtr make_cloud(const std::string &frame, std::int64_t stamp) {
  auto msg = std::make_unique<Cloud>();
  msg->header.stamp = rclcpp::Time(stamp);
  msg->header.frame_id = frame;
  msg->height = 1;
  msg->is_dense = true;
  msg->is_bigendian = false;
  msg->point_step = 26;
  using Field = sensor_msgs::msg::PointField;
  auto add = [&](const char *name, unsigned offset, std::uint8_t type) {
    auto &field = msg->fields.emplace_back();
    field.name = name;
    field.offset = offset;
    field.count = 1;
    field.datatype = type;
  };
  add("x", 0, Field::FLOAT32);
  add("y", 4, Field::FLOAT32);
  add("z", 8, Field::FLOAT32);
  add("intensity", 12, Field::FLOAT32);
  add("ring", 16, Field::UINT16);
  add("timestamp", 18, Field::FLOAT64);
  msg->data.reserve(21'000 * msg->point_step);
  return msg;
}
}  // namespace

bool valid_datagram(std::uint16_t source_port, std::span<const std::uint8_t> bytes) {
  // SDK2 callbacks do not carry recvfrom's byte count. Validate before dispatch.
  if (bytes.size() < header_size) return false;
  LivoxLidarEthernetPacket packet{};
  std::memcpy(&packet, bytes.data(), header_size);
  if (packet.version != 0 || packet.time_type > 2 || packet.length != bytes.size())
    return false;
  if (source_port == 56300) {
    if (packet.data_type != kLivoxLidarCartesianCoordinateHighData ||
        packet.dot_num != 96 || !packet.time_interval ||
        bytes.size() != header_size + 96 * sizeof(LivoxLidarCartesianHighRawPoint))
      return false;
  } else if (source_port == 56400) {
    if (packet.data_type != kLivoxLidarImuData || packet.dot_num > 1 ||
        bytes.size() != header_size + sizeof(LivoxLidarImuRawPoint))
      return false;
  } else {
    return false;
  }
  // Match SDK2 data dispatch. Some MID-360S devices leave the point CRC at
  // zero. Discovery and command CRC checks live in the protocol handlers.
  return true;
}

Converter::Converter(std::string frame) : frame_(std::move(frame)) {}

std::optional<std::int64_t> Converter::stamp(
    const LivoxLidarEthernetPacket &p, std::int64_t receipt, std::int64_t &previous) {
  const auto counter = read<std::uint64_t>(p.timestamp);
  if (counter > static_cast<std::uint64_t>(max_stamp) || receipt <= 0 || receipt > max_stamp)
    throw std::runtime_error("Livox or ROS timestamp out of range");
  const auto device = static_cast<std::int64_t>(counter);
  const auto span = p.data_type == kLivoxLidarImuData ? 0 : p.time_interval * 100;
  const auto observed = receipt - span - device;
  if (time_type_ < 0) {
    time_type_ = p.time_type;
    if (!time_type_) {
      best_offset_ = offset_ = observed;
      window_end_ = device + second;
    }
  }
  if (time_type_ != p.time_type || std::abs(observed - offset_) > second / 2)
    throw std::runtime_error("Livox timestamp source changed or ROS clock skew exceeds 500 ms");

  if (!time_type_) {
    // A shared clock for both streams. Track the least-delayed sample in each
    // second, slewing by at most 100 ns per packet to avoid a timestamp jump.
    if (device >= window_end_) {
      window_end_ = device + second;
      best_offset_ = observed;
    }
    best_offset_ = std::min(best_offset_, observed);
    offset_ += std::clamp<std::int64_t>(best_offset_ - offset_, -100, 100);
  }
  const auto result = device + offset_;
  if (result <= previous) {
    ++discarded_;
    return std::nullopt;
  }
  previous = result + span;
  return result;
}

Imu::UniquePtr Converter::imu(const LivoxLidarEthernetPacket &p, std::int64_t receipt) {
  const auto raw = read<LivoxLidarImuRawPoint>(p.data);
  if (!std::isfinite(raw.gyro_x) || !std::isfinite(raw.gyro_y) || !std::isfinite(raw.gyro_z) ||
      !std::isfinite(raw.acc_x) || !std::isfinite(raw.acc_y) || !std::isfinite(raw.acc_z)) {
    ++discarded_;
    return {};
  }
  auto t = stamp(p, receipt, previous_imu_);
  if (!t) return {};
  auto msg = std::make_unique<Imu>();
  msg->header.frame_id = frame_;
  msg->header.stamp = rclcpp::Time(*t);
  msg->orientation_covariance[0] = -1;
  msg->angular_velocity.x = raw.gyro_x;
  msg->angular_velocity.y = raw.gyro_y;
  msg->angular_velocity.z = raw.gyro_z;
  msg->linear_acceleration.x = raw.acc_x * gravity;
  msg->linear_acceleration.y = raw.acc_y * gravity;
  msg->linear_acceleration.z = raw.acc_z * gravity;
  return msg;
}

Cloud::UniquePtr Converter::points(const LivoxLidarEthernetPacket &p, std::int64_t receipt) {
  const auto last = previous_point_;
  auto t = stamp(p, receipt, previous_point_);
  if (!t) return {};
  if (cloud_ && (*t - last > 10'000'000 || cloud_->width >= 30'000)) {
    ++discarded_;
    cloud_.reset();
  }
  Cloud::UniquePtr ready;
  if (cloud_ && *t - frame_start_ >= frame_period) ready = std::move(cloud_);
  if (!cloud_) {
    frame_start_ = *t;
    cloud_ = make_cloud(frame_, *t);
  }
  auto &msg = *cloud_;
  auto offset = msg.data.size();
  msg.width += p.dot_num;
  msg.row_step = msg.width * msg.point_step;
  msg.data.resize(msg.row_step);
  const auto span_ns = p.time_interval * 100LL;
  for (unsigned i = 0; i < p.dot_num; ++i, offset += msg.point_step) {
    const auto raw = read<LivoxLidarCartesianHighRawPoint>(
        p.data + i * sizeof(LivoxLidarCartesianHighRawPoint));
    auto out = msg.data.data() + offset;
    write(out, raw.x * 0.001f);
    write(out + 4, raw.y * 0.001f);
    write(out + 8, raw.z * 0.001f);
    write(out + 12, static_cast<float>(raw.reflectivity));
    // Same logical line as livox_ros_driver2 for MID-360S, not a beam elevation.
    write(out + 16, static_cast<std::uint16_t>(i % 4));
    // Livox specifies time_interval as last minus first, in units of 100 ns.
    write(out + 18, (*t + span_ns * i / (p.dot_num - 1)) * 1e-9);
  }
  return ready;
}

std::uint64_t Converter::discarded() const { return discarded_; }
int Converter::time_type() const { return time_type_; }

}  // namespace livox
