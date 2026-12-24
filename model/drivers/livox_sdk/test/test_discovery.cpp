#include "livox_sdk/discovery.hpp"

#include <gtest/gtest.h>
#include <algorithm>
#include <cstring>
#include <string_view>

#include "comm/define.h"
#include "comm/sdk_protocol.h"

namespace livox {
namespace {
constexpr unsigned index = 7;
constexpr std::uint32_t host = 0xc0a80132;  // 192.168.1.50
constexpr std::uint32_t first = 0xc0a80169;
constexpr std::uint32_t second = first + 1;
constexpr std::uint16_t seq = 0x1234;
using Reply = std::array<std::uint8_t, 48>;

Reply ack(std::string_view serial = "MID1", std::uint32_t ip = first,
          std::uint8_t model = kLivoxLidarTypeMid360s, std::uint16_t sequence = seq,
          std::uint16_t port = 56100, std::uint8_t status = 0, std::uint8_t sender = 1,
          std::uint8_t type = 1, std::uint16_t command = 0) {
  lidar::DetectionData device{};
  device.dev_type = model;
  device.ret_code = status;
  device.cmd_port = port;
  std::memcpy(device.sn, serial.data(), std::min(sizeof(device.sn), serial.size()));
  for (int i = 0; i < 4; ++i)
    device.lidar_ip[i] = static_cast<std::uint8_t>(ip >> (24 - 8 * i));
  lidar::CommPacket packet{};
  packet.protocol = lidar::kLidarSdk;
  packet.cmd_id = command;
  packet.cmd_type = type;
  packet.sender_type = sender;
  packet.seq_num = sequence;
  packet.data = reinterpret_cast<std::uint8_t *>(&device);
  packet.data_len = sizeof(device);
  Reply reply{};
  std::uint32_t size{};
  EXPECT_EQ(0, lidar::SdkProtocol{}.Pack(reply.data(), reply.size(), &size, packet));
  EXPECT_EQ(reply.size(), size);
  return reply;
}

TEST(Discovery, MatchesIndependentWireExamples) {
  // Independently computed CRC-16/CCITT-FALSE and CRC-32/ISO-HDLC.
  const std::array<std::uint8_t, 24> request{0xaa, 0, 24, 0, 0x34, 0x12, 0,    0,    0, 0, 0, 0,
                                             0,    0, 0,  0, 0,    0,    0x27, 0x5e, 0, 0, 0, 0};
  const Reply reply{0xaa, 0,  48,  0,   0x34, 0x12, 0,    0,    0,    0,    1,    1,
                    0,    0,  0,   0,   0,    0,    0x04, 0xf6, 0x41, 0xfb, 0x51, 0x76,
                    0,    35, 'M', 'I', 'D',  '1',  0,    0,    0,    0,    0,    0,
                    0,    0,  0,   0,   0,    0,    192,  168,  1,    105,  0x24, 0xdb};
  DiscoveryWindow window(host, index, seq);
  EXPECT_EQ(request, window.request());
  EXPECT_EQ(reply, ack());
  window.observe(reply, first, 56000, index);
  window.observe(reply, first, 56000, index);
  const auto result = window.select("");
  ASSERT_TRUE(result.device);
  EXPECT_EQ("MID1", result.device->serial);
  EXPECT_EQ("192.168.1.105", result.device->ip);
  EXPECT_EQ(35, result.device->type);
}

TEST(Discovery, ValidatesSizeCrcSenderCommandStatusPortAndSerial) {
  auto bytes = ack();
  for (std::size_t i = 0; i < bytes.size(); ++i) {
    EXPECT_FALSE(decode_detection(std::span(bytes).first(i)));
    auto corrupt = bytes;
    corrupt[i] ^= 1;
    EXPECT_FALSE(decode_detection(corrupt));
  }
  std::vector<std::uint8_t> oversized(bytes.begin(), bytes.end());
  oversized.push_back(0);
  EXPECT_FALSE(decode_detection(oversized));
  EXPECT_FALSE(decode_detection(ack("")));
  EXPECT_FALSE(decode_detection(ack("BAD\nSN")));
  EXPECT_FALSE(decode_detection(ack("0123456789ABCDEF")));
  EXPECT_FALSE(decode_detection(ack("A", first, 35, seq, 56101)));
  EXPECT_FALSE(decode_detection(ack("A", first, 35, seq, 56100, 1)));
  EXPECT_FALSE(decode_detection(ack("A", first, 35, seq, 56100, 0, 0)));
  EXPECT_FALSE(decode_detection(ack("A", first, 35, seq, 56100, 0, 1, 0)));
  EXPECT_FALSE(decode_detection(ack("A", first, 35, seq, 56100, 0, 1, 1, 1)));
}

TEST(Discovery, RequiresMatchingProbePortInterfaceSourceAndSubnet) {
  DiscoveryWindow window(host, index, seq);
  window.observe(ack(), first, 56000, index + 1);
  window.observe(ack(), first, 56100, index);
  window.observe(ack(), second, 56000, index);
  window.observe(ack("MID1", first, 35, seq - 1), first, 56000, index);
  for (const auto ip : {host, 0xc0a80100U, 0xc0a801ffU, 0xc0a80201U})
    window.observe(ack("MID1", ip), ip, 56000, index);
  EXPECT_FALSE(window.select("").device);
  window.observe(ack(), first, 56000, index);
  EXPECT_TRUE(window.select("").device);
}

TEST(Discovery, ReportsWrongModelAndSerial) {
  DiscoveryWindow window(host, index, seq);
  window.observe(ack("OTHER", first, kLivoxLidarTypeMid360), first, 56000, index);
  EXPECT_NE(std::string::npos, window.select("").reason.find("type 9"));
  window.observe(ack("MID2", second), second, 56000, index);
  EXPECT_TRUE(window.select("").device);
  EXPECT_FALSE(window.select("OTHER").device);
  EXPECT_NE(std::string::npos, window.select("ABSENT").reason.find("ABSENT"));
}

TEST(Discovery, RequiresUniqueMatchInEitherArrivalOrder) {
  for (const bool reverse : {false, true}) {
    DiscoveryWindow window(host, index, seq);
    for (const bool use_first : {reverse, !reverse}) {
      const auto ip = use_first ? first : second;
      window.observe(ack(use_first ? "A" : "B", ip), ip, 56000, index);
    }
    EXPECT_NE(std::string::npos, window.select("").reason.find("conflict"));
    const auto bound = window.select("B");
    ASSERT_TRUE(bound.device);
    EXPECT_EQ("192.168.1.106", bound.device->ip);
  }
}

TEST(Discovery, SameIpOrSerialWithInconsistentIdentityFailsClosed) {
  for (const auto ip : {first, second}) {
    DiscoveryWindow window(host, index, seq);
    window.observe(ack(), first, 56000, index);
    window.observe(ack(ip == first ? "OTHER" : "MID1", ip), ip, 56000, index);
    EXPECT_FALSE(window.select("").device);
    EXPECT_NE(std::string::npos, window.select("MID1").reason.find("IP/SN conflict"));
  }
}

TEST(Discovery, CancellationAndWrongHostStopBeforeSocketCreation) {
  std::stop_source stopped;
  stopped.request_stop();
  EXPECT_EQ("discovery cancelled", discover("192.168.1.50", "", stopped.get_token()).reason);
  EXPECT_FALSE(discover("192.168.1.102", "", {}).device);
}
}  // namespace
}  // namespace livox
