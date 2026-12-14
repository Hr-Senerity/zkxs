#pragma once

#include <charconv>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <optional>

#include <diagnostic_msgs/msg/diagnostic_status.hpp>

namespace zkxs_vehicle_gateway
{
// The SDK supplies SOC in percent on its 1 Hz serial diagnostic. Voltage is independent.
class BatteryReading
{
public:
  using Clock = std::chrono::steady_clock;
  using Status = diagnostic_msgs::msg::DiagnosticStatus;

  void update(const Status & status, std::int64_t stamp_ns, std::int64_t now_ns,
    Clock::time_point received)
  {
    if (status.name != "track_sdk/serial" || status.hardware_id != "STM32") {
      return;
    }
    if (stamp_ns <= 0 || stamp_ns > now_ns) {
      percent_.reset();
      return;
    }
    if (stamp_ns <= stamp_ns_ && stamp_ns_ <= now_ns && received - received_ < lifetime) {
      return;
    }
    stamp_ns_ = stamp_ns;
    received_ = received;
    percent_.reset();
    if (status.level >= Status::ERROR ||
      (status.message != "FEEDBACK_READY" && status.message != "FEEDBACK_INCOMPLETE"))
    {
      return;
    }
    for (const auto & field : status.values) {
      if (field.key != "battery_pct") {continue;}
      const auto * first = field.value.data();
      const auto * end = first + field.value.size();
      double value{};
      const auto result = std::from_chars(first, end, value, std::chars_format::fixed);
      if (percent_ || result.ec != std::errc{} || result.ptr != end ||
        !std::isfinite(value) || value < 0 || value > 100)
      {
        percent_.reset();
        return;
      }
      percent_ = value;
    }
  }

  std::optional<double> read(std::int64_t now_ns, Clock::time_point now) const
  {
    if (!percent_ || now_ns < stamp_ns_ ||
      std::chrono::nanoseconds(now_ns - stamp_ns_) >= lifetime || now - received_ >= lifetime)
    {
      return std::nullopt;
    }
    return percent_;
  }

private:
  static constexpr auto lifetime = std::chrono::seconds(2);
  std::int64_t stamp_ns_{};
  Clock::time_point received_{};
  std::optional<double> percent_;
};
}
