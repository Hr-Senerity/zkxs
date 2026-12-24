#include "livox_sdk/session.hpp"

#include <livox_lidar_api.h>

#include <cstdio>
#include <cstring>
#include <memory>
#include <stdexcept>
#include <string_view>
#include <unistd.h>

namespace livox {
namespace {
std::int64_t steady_ms() {
  using namespace std::chrono;
  return duration_cast<milliseconds>(steady_clock::now().time_since_epoch()).count();
}

bool initialize(const std::string &json) {
  // SDK2 parses a path synchronously. Use an anonymous file, never the vehicle
  // config directory. The temporary file is closed at the end of this call.
  auto close_file = [](FILE *f) { std::fclose(f); };
  std::unique_ptr<FILE, decltype(close_file)> file(std::tmpfile(), close_file);
  if (!file || std::fwrite(json.data(), 1, json.size(), file.get()) != json.size() ||
      std::fflush(file.get()) != 0)
    throw std::runtime_error("cannot prepare SDK2 configuration");
  const auto path = "/proc/self/fd/" + std::to_string(fileno(file.get()));
  return LivoxLidarSdkInit(path.c_str());
}
}  // namespace

Health check_streams(std::int64_t now_ms, std::int64_t start_ms,
                     std::int64_t points_ms, std::int64_t imu_ms) {
  if ((points_ms && now_ms - points_ms > 1000) || (imu_ms && now_ms - imu_ms > 1000))
    return Health::stale;
  if (points_ms && imu_ms) return Health::ready;
  return now_ms - start_ms > 12'000 ? Health::stale : Health::waiting;
}

Session::Session(const Config &cfg, const DiscoveryResult &found, Outputs outputs)
    : link(cfg, found), outputs_(std::move(outputs)), converter_(cfg.frame),
      start_ms_(steady_ms()) {
  auto json = sdk_config(cfg, link.device);
  // Install callbacks before SDK2 starts any thread. InfoChange is one-shot.
  SetLivoxLidarInfoChangeCallback(identified, this);
  SetLivoxLidarPointCloudCallBack(packet, this);
  SetLivoxLidarImuDataCallback(packet, this);
  if (!initialize(json)) throw std::runtime_error("SDK2 initialization failed on " + link.interface);
  if (!LivoxLidarSdkStart()) {
    LivoxLidarSdkUninit();
    throw std::runtime_error("SDK2 start failed");
  }
}

Session::~Session() {
  stopping_ = true;
  LivoxLidarSdkUninit();
}

void Session::identified(std::uint32_t handle, const LivoxLidarInfo *info, void *context) {
  auto &self = *static_cast<Session *>(context);
  if (self.stopping_ || self.link.conflict) return;
  if (!info || handle != self.link.handle || info->dev_type != self.link.device.type ||
      std::string_view(info->sn, strnlen(info->sn, sizeof(info->sn))) != self.link.device.serial ||
      std::string_view(info->lidar_ip, strnlen(info->lidar_ip, sizeof(info->lidar_ip))) != self.link.device.ip) {
    self.link.conflict = true;
    return;
  }
  if (SetLivoxLidarWorkMode(handle, kLivoxLidarNormal, configured, context) ||
      SetLivoxLidarPclDataType(handle, kLivoxLidarCartesianCoordinateHighData, configured, context) ||
      EnableLivoxLidarImuData(handle, configured, context))
    self.fault_ = "MID-360S configuration request failed";
}

void Session::configured(livox_status status, std::uint32_t handle,
                         LivoxLidarAsyncControlResponse *result, void *context) {
  auto &self = *static_cast<Session *>(context);
  if (status != kLivoxLidarStatusSuccess || !result || result->ret_code || result->error_key ||
      handle != self.link.handle) {
    self.fault_ = "MID-360S work mode, Cartesian output or IMU not acknowledged";
    return;
  }
  ++self.acknowledged_;
}

void Session::packet(std::uint32_t handle, std::uint8_t type,
                     LivoxLidarEthernetPacket *p, void *context) {
  auto &self = *static_cast<Session *>(context);
  if (!p || self.stopping_ || self.fault_ || self.acknowledged_ != 3 ||
      self.link.conflict || handle != self.link.handle || type != self.link.device.type) return;
  try {
    // A stream may resume between watchdog polls. It must not revive stale
    // ownership before the next identity check.
    if (check_streams(steady_ms(), self.start_ms_, self.points_ms_, self.imu_ms_) == Health::stale)
      return;
    const auto receipt = self.outputs_.now();
    if (p->data_type == kLivoxLidarImuData) {
      if (auto msg = self.converter_.imu(*p, receipt)) {
        self.outputs_.imu(std::move(msg));
        self.imu_ms_ = steady_ms();
        ++self.samples;
      }
    } else if (auto msg = self.converter_.points(*p, receipt)) {
      self.outputs_.points(std::move(msg));
      self.points_ms_ = steady_ms();
      ++self.clouds;
    }
    self.time_type = self.converter_.time_type();
    self.discarded = self.converter_.discarded();
  } catch (const std::runtime_error &) {
    self.fault_ = "MID-360S clock discontinuity or ROS publication failure";
  } catch (...) {
    self.fault_ = "MID-360S conversion failed";
  }
}

Health Session::health() const {
  if (link.conflict) throw std::runtime_error("MID-360S device conflict or identity changed");
  if (auto error = fault_.load()) throw std::runtime_error(error);
  if (link.work_state == kLivoxLidarError)
    throw std::runtime_error("MID-360S reports device error");
  return check_streams(steady_ms(), start_ms_, points_ms_, imu_ms_);
}

}  // namespace livox
