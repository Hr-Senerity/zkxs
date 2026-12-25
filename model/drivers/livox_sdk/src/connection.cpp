#include "livox_sdk/connection.hpp"
#include "livox_sdk/conversion.hpp"

#include <comm/sdk_protocol.h>
#include <yaml-cpp/yaml.h>

#include <arpa/inet.h>
#include <net/if.h>
#include <sys/socket.h>

#include <algorithm>
#include <cstring>
#include <stdexcept>

namespace {
std::atomic<livox::Connection *> active{};

bool valid_peer(std::uint32_t ip) {
  const auto host = ntohl(ip);
  const auto suffix = host & 255;
  return (host >> 8) == 0xc0a801 && suffix && suffix != 50 && suffix != 255;
}

bool valid_serial(const std::string &sn) {
  return sn.size() < 16 && std::all_of(sn.begin(), sn.end(), [](unsigned char c) {
    return c >= 33 && c <= 126;
  });
}

std::uint16_t u16(const std::uint8_t *p) {
  std::uint16_t value;
  std::memcpy(&value, p, sizeof(value));
  return value;
}

// Read only the two fixed-size status fields we consume, without handing
// unknown or malformed TLVs to SDK2's generic JSON state decoder.
void read_state(livox::Connection &link, std::span<const std::uint8_t> bytes) {
  if (bytes.size() < 28 || u16(bytes.data() + 8) != 0x0102 || bytes[10] != 0) return;
  livox::lidar::SdkProtocol parser;
  if (!parser.CheckPreamble(const_cast<std::uint8_t *>(bytes.data()), bytes.size())) return;
  auto count = u16(bytes.data() + 24);
  auto rest = bytes.subspan(28);
  int state = -1, status = -1;
  for (unsigned i = 0; i < count; ++i) {
    if (rest.size() < 4) return;
    auto key = u16(rest.data()), length = u16(rest.data() + 2);
    rest = rest.subspan(4);
    if (length > rest.size()) return;
    if (key == kKeyCurWorkState && length == 1) state = rest[0];
    if (key == kKeyLidarDiagStatus && length == 2) status = u16(rest.data());
    rest = rest.subspan(length);
  }
  if (state >= 0) link.work_state = state;
  if (status >= 0) link.device_status = status;
}
}  // namespace

namespace livox {
Config load_config(const std::string &path) {
  const auto root = YAML::LoadFile(path);
  const auto options = root["livox"];
  Config cfg{options["host_ip"].as<std::string>(), options["sn"].as<std::string>(),
             options["frame_id"].as<std::string>()};
  if (cfg.host_ip != "192.168.1.50" ||
      root["host_network"]["ipv4_cidr"].as<std::string>() != cfg.host_ip + "/24" ||
      !valid_serial(cfg.serial) || cfg.frame != "lidar_link" ||
      options["discovery_port"].as<int>() != 56000 || options["control_port"].as<int>() != 56101 ||
      options["state_port"].as<int>() != 56201 || options["point_port"].as<int>() != 56301 ||
      options["imu_port"].as<int>() != 56401 || options["log_port"].as<int>() != 56501)
    throw std::invalid_argument("invalid MID-360S network, serial number or frame");
  return cfg;
}

std::string sdk_config(const Config &cfg, const Device &device) {
  in_addr addr{};
  if (cfg.host_ip != "192.168.1.50" || inet_pton(AF_INET, device.ip.c_str(), &addr) != 1 ||
      !valid_peer(addr.s_addr) || device.type != kLivoxLidarTypeMid360s || device.serial.empty() ||
      !valid_serial(device.serial) || (!cfg.serial.empty() && device.serial != cfg.serial))
    throw std::invalid_argument("invalid MID-360S selection");
  // SDK2's array form with lidar_ip creates exactly one custom device and no
  // type-wide default. The device's own network settings are never written.
  return R"({"Mid360s":{"lidar_net_info":{"cmd_data_port":56100,"push_msg_port":56200,
    "point_data_port":56300,"imu_data_port":56400,"log_data_port":56500},
    "host_net_info":[{"host_ip":")" + cfg.host_ip + R"(","lidar_ip":[")" + device.ip +
    R"("],"cmd_data_port":56101,"push_msg_port":56201,
    "point_data_port":56301,"imu_data_port":56401,"log_data_port":56501}]}})";
}

Connection::Connection(const Config &config, const DiscoveryResult &result)
    : device(result.device.value()), interface(result.interface),
      handle(inet_addr(device.ip.c_str())), pinned_(!config.serial.empty()) {
  if (interface.empty() || interface.size() >= IFNAMSIZ)
    throw std::invalid_argument("missing or invalid MID-360S interface");
  Connection *empty = nullptr;
  if (!active.compare_exchange_strong(empty, this))
    throw std::runtime_error("SDK2 is already in use");
}

Connection::~Connection() { active.store(nullptr); }

bool Connection::bind_to_device(int fd) const {
  return setsockopt(fd, SOL_SOCKET, SO_BINDTODEVICE, interface.c_str(), interface.size() + 1) == 0;
}

bool Connection::accept(std::uint32_t source, std::uint16_t port,
                        std::span<const std::uint8_t> bytes) {
  if (conflict || !valid_peer(source)) return false;
  if (port == 56000) {
    const auto reply = decode_detection(bytes);
    if (!reply || inet_addr(reply->ip.c_str()) != source) return false;
    if (source != handle) {
      if (reply->type == kLivoxLidarTypeMid360s && (!pinned_ || reply->serial == device.serial))
        conflict = true;
      return false;
    }
    if (reply->serial != device.serial || reply->type != device.type) {
      conflict = true;
      return false;
    }
    return true;
  }
  if (source != handle) return false;
  if (port == 56300 || port == 56400) {
    if (valid_datagram(port, bytes)) return true;
    ++rejected;
    return false;
  }
  if (bytes.size() < 24 || u16(bytes.data() + 2) != bytes.size() || bytes[11] != 1) return false;
  if (port == 56200) {
    read_state(*this, bytes);
    return false;
  }
  if (port != 56100 || bytes[10] != 1) return false;
  // The SDK verifies command CRCs. Limit its callbacks to ACKs with enough
  // bytes for a control result or a firmware type query.
  const auto command = u16(bytes.data() + 8);
  return (command == 0x0100 && bytes.size() == 27) ||
         (command == 0x0101 && bytes.size() >= 32);
}

}  // namespace livox

extern "C" bool aether_livox_bind(int fd) {
  auto *link = active.load();
  return link && link->bind_to_device(fd);
}

extern "C" bool aether_livox_accept(std::uint32_t handle, std::uint16_t port,
                                   const char *data, int size) {
  auto *link = active.load();
  if (!link || !data || size <= 0) return false;
  try {
    return link->accept(handle, port,
        {reinterpret_cast<const std::uint8_t *>(data), static_cast<std::size_t>(size)});
  } catch (...) {
    return false;
  }
}
