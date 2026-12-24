#include "livox_sdk/discovery.hpp"

#include <arpa/inet.h>
#include <ifaddrs.h>
#include <net/if.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <bit>
#include <cerrno>
#include <chrono>
#include <cstring>
#include <memory>
#include <stdexcept>
#include <system_error>

#include "comm/define.h"
#include "comm/generate_seq.h"
#include "comm/sdk_protocol.h"

namespace livox {
namespace {
using namespace std::chrono_literals;
constexpr std::uint32_t mask = 0xffffff00U;
constexpr auto ack_size = sizeof(lidar::SdkPreamble) + sizeof(lidar::DetectionData);
static_assert(std::endian::native == std::endian::little && ack_size == 48);

DiscoveryResult failure(const std::string &reason) { return {std::nullopt, reason, {}}; }

DiscoveryResult socket_error(const char *action) {
  const std::error_code error(errno, std::generic_category());
  return failure(std::string(action) + " UDP 56000: " + error.message());
}

std::optional<Device> parse_ack(std::span<const std::uint8_t> bytes,
                                std::optional<std::uint16_t> sequence) {
  if (bytes.size() != ack_size)
    return std::nullopt;
  // SDK2's parser takes a mutable buffer. Check the exact wire size before reading the payload.
  std::array<std::uint8_t, ack_size> buf;
  std::copy(bytes.begin(), bytes.end(), buf.begin());
  lidar::SdkProtocol protocol;
  lidar::CommPacket packet{};
  if (protocol.GetPacketLen(buf.data()) != buf.size() ||
      !protocol.CheckPreamble(buf.data(), buf.size()) ||
      !protocol.ParsePacket(buf.data(), buf.size(), &packet) ||
      packet.cmd_id != lidar::kCommandIDLidarSearch || packet.cmd_type != lidar::kCommandTypeAck ||
      packet.sender_type != lidar::kLidarSend || (sequence && packet.seq_num != *sequence) ||
      packet.data_len != sizeof(lidar::DetectionData))
    return std::nullopt;

  lidar::DetectionData ack{};
  std::memcpy(&ack, packet.data, sizeof(ack));
  if (ack.ret_code != 0 ||
      (ack.dev_type == kLivoxLidarTypeMid360s && ack.cmd_port != lidar::kMid360sLidarCmdPort))
    return std::nullopt;

  // The SDK's subsequent device handshake treats sn[16] as a C string.
  const auto length = strnlen(ack.sn, sizeof(ack.sn));
  if (!length || length == sizeof(ack.sn) ||
      !std::all_of(ack.sn, ack.sn + length, [](char c) { return c >= '!' && c <= '~'; }))
    return std::nullopt;
  char ip[INET_ADDRSTRLEN]{};
  if (!inet_ntop(AF_INET, ack.lidar_ip, ip, sizeof(ip)))
    return std::nullopt;
  return Device{ip, std::string(ack.sn, length), ack.dev_type};
}

struct Socket {
  int fd = socket(AF_INET, SOCK_DGRAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
  ~Socket() {
    if (fd >= 0)
      close(fd);
  }
};

// A discovery ACK may itself be broadcast. Bind the port on the dedicated device,
// then use IP_PKTINFO for both the source IP on send and the ingress index on receive.
struct PacketInfo {
  alignas(cmsghdr) unsigned char control[CMSG_SPACE(sizeof(in_pktinfo))]{};
  iovec buffer;
  msghdr message{};

  PacketInfo(sockaddr_in &peer, std::span<std::uint8_t> bytes)
      : buffer{bytes.data(), bytes.size()} {
    message.msg_name = &peer;
    message.msg_namelen = sizeof(peer);
    message.msg_iov = &buffer;
    message.msg_iovlen = 1;
    message.msg_control = control;
    message.msg_controllen = sizeof(control);
  }
};
}  // namespace

std::optional<Device> decode_detection(std::span<const std::uint8_t> datagram) {
  return parse_ack(datagram, std::nullopt);
}

DiscoveryWindow::DiscoveryWindow(std::uint32_t host, unsigned ifindex, std::uint16_t sequence)
    : host_(host), ifindex_(ifindex), sequence_(sequence) {}

std::array<std::uint8_t, 24> DiscoveryWindow::request() const {
  std::array<std::uint8_t, sizeof(lidar::SdkPreamble)> bytes{};
  lidar::CommPacket packet{};
  packet.protocol = lidar::kLidarSdk;
  packet.seq_num = sequence_;
  packet.cmd_id = lidar::kCommandIDLidarSearch;
  packet.cmd_type = lidar::kCommandTypeCmd;
  packet.sender_type = lidar::kHostSend;
  std::uint8_t empty{};
  packet.data = &empty;
  std::uint32_t size{};
  if (lidar::SdkProtocol{}.Pack(bytes.data(), bytes.size(), &size, packet) != 0 ||
      size != bytes.size())
    throw std::runtime_error("SDK2 discovery request packing failed");
  return bytes;
}

void DiscoveryWindow::observe(std::span<const std::uint8_t> datagram, std::uint32_t source,
                              std::uint16_t port, unsigned ifindex) {
  if (!ifindex || ifindex != ifindex_ || port != lidar::kDetectionPort || !conflict_.empty())
    return;
  auto device = parse_ack(datagram, sequence_);
  if (!device)
    return;
  const auto suffix = source & ~mask;
  if ((source & mask) != (host_ & mask) || !suffix || suffix == 255 || source == host_ ||
      ntohl(inet_addr(device->ip.c_str())) != source) {
    rejected_ = "invalid source or outside lidar /24: " + device->ip;
    return;
  }
  for (const auto &seen : devices_) {
    if (seen.ip != device->ip && seen.serial != device->serial)
      continue;
    if (seen.ip != device->ip || seen.serial != device->serial || seen.type != device->type)
      conflict_ = "IP/SN conflict: " + seen.serial + "@" + seen.ip + " and " + device->serial +
                  "@" + device->ip;
    return;
  }
  devices_.push_back(std::move(*device));
}

DiscoveryResult DiscoveryWindow::select(const std::string &serial) const {
  if (!conflict_.empty())
    return failure(conflict_);
  if (devices_.empty())
    return failure(rejected_.empty() ? "no valid discovery ACK" : rejected_);
  const Device *selected = nullptr;
  const Device *other = nullptr;
  for (const auto &device : devices_) {
    if (!serial.empty() && device.serial != serial)
      continue;
    if (device.type != kLivoxLidarTypeMid360s) {
      other = &device;
      continue;
    }
    if (selected)
      return failure("MID-360S conflict: " + selected->serial + "@" + selected->ip + " and " +
                     device.serial + "@" + device.ip);
    selected = &device;
  }
  if (selected)
    return {*selected, {}, {}};
  if (other)
    return failure("expected MID-360S, received type " + std::to_string(other->type) + " from " +
                   other->serial + "@" + other->ip);
  return failure("no matching MID-360S SN " + serial);
}

DiscoveryResult discover(const std::string &host_ip, const std::string &serial,
                         std::stop_token stop, const std::string &host_interface) {
  if (stop.stop_requested())
    return failure("discovery cancelled");
  if (host_ip != "192.168.1.50")
    return failure("expected NX lidar host 192.168.1.50/24");
  const in_addr host{inet_addr(host_ip.c_str())};
  ifaddrs *list{};
  if (getifaddrs(&list) != 0)
    return socket_error("getifaddrs");
  std::unique_ptr<ifaddrs, decltype(&freeifaddrs)> guard(list, freeifaddrs);
  std::string name;
  for (auto *it = list; it; it = it->ifa_next) {
    if (!it->ifa_addr || it->ifa_addr->sa_family != AF_INET ||
        reinterpret_cast<sockaddr_in *>(it->ifa_addr)->sin_addr.s_addr != host.s_addr)
      continue;
    if (!name.empty())
      return failure("ambiguous lidar host IP " + host_ip);
    if (!(it->ifa_flags & IFF_UP) || !(it->ifa_flags & IFF_BROADCAST) ||
        (it->ifa_flags & IFF_LOOPBACK) || !it->ifa_netmask ||
        reinterpret_cast<sockaddr_in *>(it->ifa_netmask)->sin_addr.s_addr != htonl(mask))
      return failure("expected UP broadcast lidar interface with /24");
    name = it->ifa_name;
  }
  if (name.empty() || (!host_interface.empty() && name != host_interface))
    return failure("lidar interface mismatch for " + host_ip + " (" + host_interface + ")");
  const auto index = if_nametoindex(name.c_str());
  if (!index)
    return socket_error("if_nametoindex");
  Socket sock;
  if (sock.fd < 0)
    return socket_error("socket");
  const int on = 1;
  const auto name_size = static_cast<socklen_t>(name.size() + 1);
  if (setsockopt(sock.fd, SOL_SOCKET, SO_BINDTODEVICE, name.c_str(), name_size) ||
      setsockopt(sock.fd, SOL_SOCKET, SO_BROADCAST, &on, sizeof(on)) ||
      setsockopt(sock.fd, IPPROTO_IP, IP_PKTINFO, &on, sizeof(on)))
    return socket_error("setsockopt");
  sockaddr_in addr{};
  addr.sin_family = AF_INET;
  addr.sin_port = htons(lidar::kDetectionPort);
  if (bind(sock.fd, reinterpret_cast<sockaddr *>(&addr), sizeof(addr)))
    return socket_error("bind");

  const auto sequence = static_cast<std::uint16_t>(lidar::GenerateSeq::GetSeq());
  DiscoveryWindow window(ntohl(host.s_addr), index, sequence);
  auto request = window.request();
  addr.sin_addr.s_addr = INADDR_BROADCAST;
  PacketInfo tx(addr, request);
  auto *header = CMSG_FIRSTHDR(&tx.message);
  header->cmsg_level = IPPROTO_IP;
  header->cmsg_type = IP_PKTINFO;
  header->cmsg_len = CMSG_LEN(sizeof(in_pktinfo));
  in_pktinfo route{};
  route.ipi_ifindex = static_cast<int>(index);
  route.ipi_spec_dst = host;
  std::memcpy(CMSG_DATA(header), &route, sizeof(route));
  if (stop.stop_requested())
    return failure("discovery cancelled");
  if (sendmsg(sock.fd, &tx.message, 0) != static_cast<ssize_t>(request.size()))
    return socket_error("sendmsg");

  const auto deadline = std::chrono::steady_clock::now() + 1s;
  pollfd event{sock.fd, POLLIN, 0};
  while (!stop.stop_requested() && std::chrono::steady_clock::now() < deadline) {
    if (poll(&event, 1, 50) < 0) {
      if (errno == EINTR)
        continue;
      return socket_error("poll");
    }
    if (event.revents & (POLLERR | POLLNVAL | POLLHUP))
      return failure("discovery socket error");
    if (!(event.revents & POLLIN))
      continue;
    sockaddr_in peer{};
    std::array<std::uint8_t, ack_size> bytes;
    PacketInfo rx(peer, bytes);
    const auto n = recvmsg(sock.fd, &rx.message, 0);
    if (n < 0) {
      if (errno == EINTR || errno == EAGAIN)
        continue;
      return socket_error("recvmsg");
    }
    if (n != static_cast<ssize_t>(bytes.size()) || rx.message.msg_flags & (MSG_TRUNC | MSG_CTRUNC))
      continue;
    for (auto *c = CMSG_FIRSTHDR(&rx.message); c; c = CMSG_NXTHDR(&rx.message, c)) {
      if (c->cmsg_level != IPPROTO_IP || c->cmsg_type != IP_PKTINFO ||
          c->cmsg_len < CMSG_LEN(sizeof(in_pktinfo)))
        continue;
      in_pktinfo info{};
      std::memcpy(&info, CMSG_DATA(c), sizeof(info));
      if (info.ipi_addr.s_addr == host.s_addr || info.ipi_addr.s_addr == INADDR_BROADCAST ||
          info.ipi_addr.s_addr == (host.s_addr | htonl(~mask)))
        window.observe(bytes, ntohl(peer.sin_addr.s_addr), ntohs(peer.sin_port), info.ipi_ifindex);
    }
  }
  if (stop.stop_requested())
    return failure("discovery cancelled");
  auto result = window.select(serial);
  result.interface = name;
  return result;
}
}  // namespace livox
