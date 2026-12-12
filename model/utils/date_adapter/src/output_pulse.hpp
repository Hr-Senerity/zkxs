#pragma once

#include <chrono>
#include <cstdint>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>

namespace date_adapter
{
// Called by the serial output callback. Never subscribe to the raw cloud for health checks.
class OutputPulse
{
public:
  explicit OutputPulse(rclcpp::Node & node)
  : publisher_(node.create_publisher<std_msgs::msg::String>(
      "~/output_pulse", rclcpp::QoS(1).best_effort())) {}

  // Inspect every successful output, including those between rate-limited pulses.
  void sent(const builtin_interfaces::msg::Time & stamp, bool empty = false)
  {
    using namespace std::chrono_literals;
    const auto now = Clock::now();
    const auto ns = static_cast<std::int64_t>(stamp.sec) * 1000000000LL + stamp.nanosec;
    if (stamp_advances(ns, stamp.nanosec)) {
      newest_ns_ = ns;
      advanced_ = now;
      if (!empty) {
        seen_valid_ = true;
      }
    }
    if (!empty) {
      empty_run_ = 0;
    } else if (empty_run_ < empty_limit) {
      ++empty_run_;
    }
    if (now < next_) {
      return;
    }
    next_ = now + 200ms;
    std_msgs::msg::String status;
    if (newest_ns_ == 0 || now - advanced_ >= stale_interval) {
      status.data = "STALE";
    } else if (empty_run_ >= empty_limit) {
      status.data = "EMPTY";
    } else {
      status.data = seen_valid_ ? "READY" : "STARTING";
    }
    publisher_->publish(status);
  }

private:
  using Clock = std::chrono::steady_clock;

  static constexpr auto stale_interval = std::chrono::seconds(1);

  // A single delayed sample must not reset the high-water mark. After a
  // rewind of at least the stale interval, require three increasing stamps
  // in the new timeline. Only confirmed progress refreshes the watchdog.
  bool stamp_advances(std::int64_t ns, std::uint32_t nanosec)
  {
    if (ns <= 0 || nanosec >= 1000000000U) {
      rewind_count_ = 0;
      return false;
    }
    if (ns >= newest_ns_) {
      rewind_count_ = 0;
      return ns > newest_ns_;
    }
    if (rewind_count_ == 0 || ns <= rewind_last_ns_) {
      rewind_count_ = std::chrono::nanoseconds(newest_ns_ - ns) >= stale_interval ? 1U : 0U;
    } else {
      ++rewind_count_;
    }
    rewind_last_ns_ = ns;
    if (rewind_count_ < 3) {
      return false;
    }
    rewind_count_ = 0;
    return true;
  }

  std::int64_t rewind_last_ns_ = 0;
  unsigned rewind_count_ = 0;
  static constexpr unsigned empty_limit = 3;
  unsigned empty_run_ = 0;
  bool seen_valid_ = false;
  std::int64_t newest_ns_ = 0;
  Clock::time_point advanced_{};
  Clock::time_point next_{};
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr publisher_;
};
}  // namespace date_adapter
