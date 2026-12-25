#include "livox_sdk/session.hpp"
#include <gtest/gtest.h>

#include <arpa/inet.h>
#include <net/if.h>
#include <comm/define.h>
#include <comm/sdk_protocol.h>
#include <livox_lidar_api.h>
#include <rclcpp/time.hpp>
#include <yaml-cpp/yaml.h>

#include <array>
#include <cstring>
#include <limits>

namespace livox {
namespace {
using Packet = LivoxLidarEthernetPacket;
constexpr auto header = offsetof(Packet, data);
constexpr std::int64_t ros_time = 1'800'000'000'000'000'000;
const Device device{"192.168.1.105", "MID1", kLivoxLidarTypeMid360s};

template<class T>
T field(const std::uint8_t *src) {
  T value;
  std::memcpy(&value, src, sizeof(value));
  return value;
}

struct Sample {
  std::vector<std::uint8_t> bytes;
  Packet &packet() { return *reinterpret_cast<Packet *>(bytes.data()); }
  Sample(bool imu, std::uint64_t ns, std::uint8_t time_type = 0)
      : bytes(header + (imu ? sizeof(LivoxLidarImuRawPoint)
                            : 96 * sizeof(LivoxLidarCartesianHighRawPoint))) {
    auto &p = packet();
    p.length = bytes.size();
    p.time_type = time_type;
    p.dot_num = imu ? 1 : 96;
    p.time_interval = imu ? 0 : 4750;
    p.data_type = imu ? kLivoxLidarImuData : kLivoxLidarCartesianCoordinateHighData;
    std::memcpy(p.timestamp, &ns, sizeof(ns));
    if (imu) {
      LivoxLidarImuRawPoint raw{1, -2, 3, -1, .5, 1};
      std::memcpy(p.data, &raw, sizeof(raw));
    } else {
      LivoxLidarCartesianHighRawPoint raw{1500, -2000, 500, 125, 0};
      for (unsigned i = 0; i < 96; ++i) std::memcpy(p.data + i * sizeof(raw), &raw, sizeof(raw));
    }
    p.crc32 = FastCRC32{}.crc32(p.timestamp, bytes.size() - offsetof(Packet, timestamp));
  }
};

TEST(Driver, DataDispatchDoesNotRequireCRC) {
  for (bool is_imu : {false, true}) {
    Sample data(is_imu, 1000);
    const auto port = is_imu ? 56400 : 56300;
    const auto crc = data.packet().crc32;
    data.packet().crc32 = 0;
    EXPECT_TRUE(valid_datagram(port, data.bytes));
    data.packet().crc32 = crc == 1 ? 2 : 1;
    EXPECT_TRUE(valid_datagram(port, data.bytes));
    data.packet().version = 1;
    EXPECT_FALSE(valid_datagram(port, data.bytes));
    data.packet().version = 0;
    --data.packet().length;
    EXPECT_FALSE(valid_datagram(port, data.bytes));
  }
}

TEST(Driver, ValidatesWireLengthDataTypeAndTiming) {
  Sample point(false, 1000), imu(true, 1000);
  EXPECT_TRUE(valid_datagram(56300, point.bytes));
  EXPECT_TRUE(valid_datagram(56400, imu.bytes));
  EXPECT_FALSE(valid_datagram(56400, point.bytes));
  EXPECT_FALSE(valid_datagram(56300, imu.bytes));
  point.packet().dot_num = 0;
  EXPECT_FALSE(valid_datagram(56300, point.bytes));
  point.packet().dot_num = 96;
  point.packet().time_interval = 0;
  EXPECT_FALSE(valid_datagram(56300, point.bytes));
  point.packet().time_interval = 4750;
  point.packet().data_type = kLivoxLidarImuData;
  EXPECT_FALSE(valid_datagram(56300, point.bytes));
  imu.packet().time_type = 3;
  EXPECT_FALSE(valid_datagram(56400, imu.bytes));
  imu.packet().time_type = 1;
  imu.bytes.pop_back();
  EXPECT_FALSE(valid_datagram(56400, imu.bytes));
  EXPECT_FALSE(valid_datagram(56400, {}));
}

TEST(Driver, SharedClockSIAndPointFields) {
  Converter convert("lidar_link");
  Sample p(false, 1'000'000), imu(true, 2'000'000);
  EXPECT_FALSE(convert.points(p.packet(), ros_time + 475'000));
  auto m = convert.imu(imu.packet(), ros_time + 1'050'000);
  ASSERT_TRUE(m);
  EXPECT_EQ(m->header.frame_id, "lidar_link");
  EXPECT_EQ(rclcpp::Time(m->header.stamp).nanoseconds(), ros_time + 1'000'000);
  EXPECT_DOUBLE_EQ(m->angular_velocity.x, 1);
  EXPECT_DOUBLE_EQ(m->angular_velocity.y, -2);
  EXPECT_DOUBLE_EQ(m->angular_velocity.z, 3);
  EXPECT_DOUBLE_EQ(m->linear_acceleration.x, -9.80665);
  EXPECT_DOUBLE_EQ(m->linear_acceleration.y, 4.903325);
  EXPECT_DOUBLE_EQ(m->linear_acceleration.z, 9.80665);
  EXPECT_EQ(m->orientation_covariance[0], -1);
  EXPECT_FALSE(convert.imu(imu.packet(), ros_time + 2'000'000));
  Cloud::UniquePtr cloud;
  for (unsigned i = 1; i <= 209; ++i) {
    auto delta = 480'000LL * i;
    Sample next(false, delta + 1'000'000);
    cloud = convert.points(next.packet(), ros_time + delta + 475'000);
  }
  ASSERT_TRUE(cloud);
  EXPECT_EQ(cloud->header.frame_id, "lidar_link");
  EXPECT_EQ(rclcpp::Time(cloud->header.stamp).nanoseconds(), ros_time);
  EXPECT_EQ(cloud->width, 209 * 96U);
  EXPECT_EQ(cloud->point_step, 26U);
  EXPECT_EQ(cloud->row_step, cloud->width * 26);
  EXPECT_EQ(cloud->data.size(), cloud->row_step);
  ASSERT_EQ(cloud->fields.size(), 6U);
  EXPECT_EQ(cloud->fields.back().name, "timestamp");
  EXPECT_EQ(cloud->fields.back().offset, 18U);
  auto data = cloud->data.data();
  EXPECT_FLOAT_EQ(field<float>(data), 1.5f);
  EXPECT_FLOAT_EQ(field<float>(data + 4), -2);
  EXPECT_FLOAT_EQ(field<float>(data + 8), .5f);
  EXPECT_FLOAT_EQ(field<float>(data + 12), 125);
  EXPECT_EQ(field<std::uint16_t>(data + 3 * 26 + 16), 3);
  EXPECT_NEAR(field<double>(data + 18), ros_time * 1e-9, 3e-7);
  EXPECT_NEAR(field<double>(data + 95 * 26 + 18), (ros_time + 475'000) * 1e-9, 3e-7);
  EXPECT_EQ(convert.discarded(), 1U);
}

TEST(Driver, SyncedClockAndDiscontinuities) {
  for (unsigned type : {1, 2}) {
    Converter convert("lidar_link");
    Sample imu(true, ros_time, type);
    auto m = convert.imu(imu.packet(), ros_time + 150'000);
    ASSERT_TRUE(m);
    EXPECT_EQ(rclcpp::Time(m->header.stamp).nanoseconds(), ros_time);
    EXPECT_THROW(convert.imu(imu.packet(), ros_time + 900'000'000), std::runtime_error);
    imu.packet().time_type = 0;
    EXPECT_THROW(convert.imu(imu.packet(), ros_time), std::runtime_error);
    float bad = std::numeric_limits<float>::quiet_NaN();
    std::memcpy(imu.packet().data, &bad, sizeof(bad));
    EXPECT_FALSE(convert.imu(imu.packet(), ros_time));
  }
}

TEST(Driver, RequiresBothStreamsAndTimesOut) {
  EXPECT_EQ(check_streams(1500, 1000, 1400, 0), Health::waiting);
  EXPECT_EQ(check_streams(1500, 1000, 0, 1490), Health::waiting);
  EXPECT_EQ(check_streams(1500, 1000, 1400, 1490), Health::ready);
  EXPECT_EQ(check_streams(2600, 1000, 1500, 2590), Health::stale);
  EXPECT_EQ(check_streams(2600, 1000, 2590, 1500), Health::stale);
  EXPECT_EQ(check_streams(14000, 1000, 0, 0), Health::stale);
}

TEST(Driver, RuntimeWhitelistAndExclusiveOwnership) {
  auto cfg = load_config(DEFAULT_CONFIG);
  auto yaml = YAML::Load(sdk_config(cfg, device));
  auto hosts = yaml["Mid360s"]["host_net_info"];
  ASSERT_EQ(hosts.size(), 1U);
  EXPECT_EQ(hosts[0]["host_ip"].as<std::string>(), cfg.host_ip);
  ASSERT_EQ(hosts[0]["lidar_ip"].size(), 1U);
  EXPECT_EQ(hosts[0]["lidar_ip"][0].as<std::string>(), device.ip);
  auto wrong = device;
  wrong.ip = "10.0.0.1";
  EXPECT_THROW(sdk_config(cfg, wrong), std::invalid_argument);
  wrong = device;
  wrong.type = kLivoxLidarTypeMid360;
  EXPECT_THROW(sdk_config(cfg, wrong), std::invalid_argument);
  cfg.serial = "OTHER";
  EXPECT_THROW(sdk_config(cfg, device), std::invalid_argument);
  cfg.serial.clear();
  DiscoveryResult found{device, {}, "unused"};
  Connection one(cfg, found);
  EXPECT_THROW(Connection(cfg, found), std::runtime_error);
  Sample imu(true, 1000);
  EXPECT_TRUE(one.accept(one.handle, 56400, imu.bytes));
  EXPECT_FALSE(one.accept(inet_addr("192.168.1.106"), 56400, imu.bytes));
  EXPECT_FALSE(one.accept(one.handle, 56100, imu.bytes));
  EXPECT_FALSE(one.accept(one.handle, 56300, imu.bytes));
  EXPECT_EQ(one.rejected.load(), 1U);
}

TEST(Driver, SdkRollbackWithoutNetwork) {
  // Linux cannot bind a device name >= IFNAMSIZ. Use a syntactically valid
  // but nonexistent NIC and verify it before entering the real SDK.
  const std::string nic = "aether-nosuch0";
  ASSERT_EQ(if_nametoindex(nic.c_str()), 0U);
  auto cfg = load_config(DEFAULT_CONFIG);
  DiscoveryResult found{device, {}, nic};
  for (int i = 0; i < 2; ++i) {
    try {
      Session session(cfg, found, {});
      FAIL() << "unexpected socket setup";
    } catch (const std::runtime_error &e) {
      EXPECT_NE(std::string(e.what()).find("initialization failed"), std::string::npos);
    }
  }
}
}  // namespace
}  // namespace livox
