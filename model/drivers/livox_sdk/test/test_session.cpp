#include "livox_sdk/session.hpp"

#include <gtest/gtest.h>
#include <comm/define.h>
#include <comm/sdk_protocol.h>
#include <arpa/inet.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <array>
#include <chrono>
#include <cstring>
#include <filesystem>
#include <map>
#include <thread>

// Only this executable redirects the static SDK's datagram calls. All commands
// and responses travel over anonymous AF_UNIX pairs, including discovery.
namespace {
struct Endpoint {
  int peer;
  std::uint16_t port;
};
std::map<int, Endpoint> endpoints;
std::uint32_t address;
std::uint16_t fail_port{};

struct Cleanup {
  ~Cleanup() {
    fail_port = 0;
    for (auto &[fd, endpoint] : endpoints) close(endpoint.peer);
    endpoints.clear();
  }
};

int peer(std::uint16_t port) {
  for (auto &[fd, endpoint] : endpoints)
    if (endpoint.port == port) return endpoint.peer;
  return -1;
}
}  // namespace

extern "C" int __wrap_bind(int fd, const sockaddr *addr, socklen_t) {
  if (addr->sa_family != AF_INET) return -1;
  auto &ip = *reinterpret_cast<const sockaddr_in *>(addr);
  if (fail_port && ntohs(ip.sin_port) == fail_port) return -1;
  int pair[2];
  if (socketpair(AF_UNIX, SOCK_DGRAM | SOCK_NONBLOCK, 0, pair) != 0) return -1;
  if (dup2(pair[0], fd) < 0) return -1;
  close(pair[0]);
  const auto port = ip.sin_addr.s_addr == INADDR_BROADCAST ? 0 : ntohs(ip.sin_port);
  endpoints.emplace(fd, Endpoint{pair[1], static_cast<std::uint16_t>(port)});
  return 0;
}

extern "C" ssize_t __wrap_sendto(int fd, const void *data, size_t n, int,
                                 const sockaddr *dst, socklen_t) {
  auto &ip = *reinterpret_cast<const sockaddr_in *>(dst);
  if (ip.sin_addr.s_addr != address && ip.sin_addr.s_addr != INADDR_BROADCAST) return -1;
  if (!endpoints.contains(fd)) return -1;
  return send(fd, data, n, 0);
}

extern "C" ssize_t __wrap_recvfrom(int fd, void *data, size_t n, int, sockaddr *src, socklen_t *) {
  auto &ip = *reinterpret_cast<sockaddr_in *>(src);
  const auto port = endpoints.at(fd).port;
  ip.sin_family = AF_INET;
  ip.sin_addr.s_addr = address;
  ip.sin_port = htons(port == 56000 ? port : port - 1);
  return recv(fd, data, n, 0);
}

namespace livox {
namespace {
using namespace std::chrono_literals;
using Bytes = std::vector<std::uint8_t>;

void reply(int port, std::uint16_t command, Bytes payload) {
  pollfd pfd{peer(port), POLLIN, 0};
  ASSERT_EQ(poll(&pfd, 1, 2500), 1) << "no request on " << port;
  std::array<std::uint8_t, 1500> input{};
  auto bytes = recv(pfd.fd, input.data(), input.size(), 0);
  ASSERT_GE(bytes, 24);
  lidar::SdkProtocol codec;
  ASSERT_TRUE(codec.CheckPreamble(input.data(), bytes));
  lidar::CommPacket request{};
  ASSERT_TRUE(codec.ParsePacket(input.data(), bytes, &request));
  ASSERT_EQ(request.cmd_id, command);
  request.cmd_type = lidar::kCommandTypeAck;
  request.sender_type = lidar::kLidarSend;
  request.data = payload.data();
  request.data_len = payload.size();
  std::uint32_t count{};
  ASSERT_EQ(codec.Pack(input.data(), input.size(), &count, request), 0);
  ASSERT_EQ(send(pfd.fd, input.data(), count, 0), count);
}

Bytes detection(const Device &dev) {
  lidar::DetectionData ack{};
  ack.dev_type = dev.type;
  ack.cmd_port = 56100;
  std::memcpy(ack.sn, dev.serial.data(), dev.serial.size());
  std::memcpy(ack.lidar_ip, &address, sizeof(address));
  Bytes bytes(sizeof(ack));
  std::memcpy(bytes.data(), &ack, sizeof(ack));
  return bytes;
}

void push(bool imu, std::uint64_t ns) {
  Bytes bytes(36 + (imu ? 24 : 96 * 14));
  auto &p = *reinterpret_cast<LivoxLidarEthernetPacket *>(bytes.data());
  p.length = bytes.size();
  p.data_type = imu ? 0 : 1;
  p.dot_num = imu ? 1 : 96;
  p.time_interval = imu ? 0 : 4750;
  std::memcpy(p.timestamp, &ns, sizeof(ns));
  p.data[0] = 1;
  // Match the captured MID-360S stream: populated IMU CRC, zero point CRC.
  p.crc32 = imu ? FastCRC32{}.crc32(p.timestamp, bytes.size() - 28) : 0;
  int fd = peer(imu ? 56401 : 56301);
  ASSERT_EQ(send(fd, bytes.data(), bytes.size(), 0), static_cast<ssize_t>(bytes.size()));
}

TEST(Session, FailedImuBindReleasesPartialSession) {
  auto fds = [] {
    using Iterator = std::filesystem::directory_iterator;
    return std::distance(Iterator("/proc/self/fd"), Iterator{});
  };
  const Device dev{"192.168.1.105", "MID1", kLivoxLidarTypeMid360s};
  const auto cfg = load_config(DEFAULT_CONFIG);
  const auto before = fds();
  for (int attempt = 0; attempt < 2; ++attempt) {
    Cleanup cleanup;
    fail_port = 56401;
    EXPECT_THROW(Session(cfg, {dev, {}, "lo"}, {}), std::runtime_error);
    EXPECT_GE(peer(56301), 0);  // The point socket had already been acquired.
  }
  EXPECT_EQ(fds(), before);
}

TEST(Session, FullSdkHandshakeStreamingAndReplacement) {
  for (auto ip : {"192.168.1.105", "192.168.1.107"}) {
    Cleanup cleanup;
    address = inet_addr(ip);
    Device dev{ip, "MID1", kLivoxLidarTypeMid360s};
    auto cfg = load_config(DEFAULT_CONFIG);
    Session session(cfg, {dev, {}, "lo"}, {
      [] { return 1'800'000'000'000'000'000LL; },
      [](Cloud::UniquePtr cloud) { EXPECT_EQ(cloud->width, 209 * 96U); },
      [](Imu::UniquePtr msg) { EXPECT_EQ(msg->header.frame_id, "lidar_link"); }});
    EXPECT_EQ(session.health(), Health::waiting);
    ASSERT_NO_FATAL_FAILURE(reply(56000, 0, detection(dev)));
    ASSERT_NO_FATAL_FAILURE(reply(56101, 0x0101, {0, 1, 0, 0x10, 0x80, 1, 0, 1}));
    ASSERT_NO_FATAL_FAILURE(reply(56000, 0, detection(dev)));
    // SDK host destinations, then work mode, point data type and IMU.
    for (int i = 0; i < 4; ++i)
      ASSERT_NO_FATAL_FAILURE(reply(56101, 0x0100, {0, 0, 0}));
    for (int i = 0; i < 30 && !session.samples; ++i) {
      push(true, 500'000 + i * 1000);
      std::this_thread::sleep_for(5ms);
    }
    ASSERT_EQ(session.samples.load(), 1U);
    EXPECT_EQ(session.health(), Health::waiting);
    for (unsigned i = 0; i <= 209; ++i) {
      push(false, 1'000'000 + 480'000 * i);
      if (i % 20 == 0) std::this_thread::sleep_for(1ms);
    }
    for (int i = 0; i < 50 && !session.clouds; ++i) std::this_thread::sleep_for(5ms);
    EXPECT_EQ(session.clouds.load(), 1U);
    EXPECT_EQ(session.health(), Health::ready);
    if (dev.ip == "192.168.1.105") {
      std::this_thread::sleep_for(1100ms);
      EXPECT_EQ(session.health(), Health::stale);
      push(true, 110'000'000);
      std::this_thread::sleep_for(30ms);
      EXPECT_EQ(session.samples.load(), 1U);
    } else {
      dev.serial = "OTHER";
      ASSERT_NO_FATAL_FAILURE(reply(56000, 0, detection(dev)));
      for (int i = 0; i < 50 && !session.link.conflict; ++i) std::this_thread::sleep_for(5ms);
      EXPECT_THROW(session.health(), std::runtime_error);
    }
  }
}
}  // namespace
}  // namespace livox
