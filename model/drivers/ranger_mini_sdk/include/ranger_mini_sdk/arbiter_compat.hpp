#pragma once

#include <concepts>
#include <cstdint>
#include <zkxs_velocity_arbiter/msg/arbiter_status.hpp>
#include <zkxs_velocity_arbiter/msg/authorized_twist.hpp>
#include <zkxs_velocity_arbiter/msg/drive_safety.hpp>

#if __has_include(<zkxs_velocity_arbiter/estop_source.hpp>)
#include <zkxs_velocity_arbiter/estop_source.hpp>
#endif

namespace rm3::bridge {
namespace msg = zkxs_velocity_arbiter::msg;

// The original project can consume feedback without the RM3 control extensions.
// Partial upgrades must not accidentally enable a command path.
template<class Drive, class Status, class Twist>
concept Handshake = requires(Drive d, Status a, Twist t) {
  { d.mode_handshake_version } -> std::same_as<std::uint8_t &>;
  { d.current_control_mode } -> std::same_as<std::uint8_t &>;
  { d.target_control_mode } -> std::same_as<std::uint8_t &>;
  { d.mode_switching } -> std::same_as<bool &>;
  { d.steering_aligned } -> std::same_as<bool &>;
  { d.mode_ready } -> std::same_as<bool &>;
  { d.mode_authorization_epoch } -> std::same_as<std::uint64_t &>;
  { a.rm3_mode_request } -> std::same_as<std::uint8_t &>;
  { t.rm3_mode_request } -> std::same_as<std::uint8_t &>;
};

#if __has_include(<zkxs_velocity_arbiter/estop_source.hpp>)
inline constexpr bool control_interface =
  Handshake<msg::DriveSafety, msg::ArbiterStatus, msg::AuthorizedTwist>;

inline bool sources_known(const msg::DriveSafety &sample, bool body_only) {
  return control_interface &&
    zkxs_velocity_arbiter::estop_source::required_valid(sample,body_only);
}
#else
inline constexpr bool control_interface = false;

inline bool sources_known(const msg::DriveSafety &, bool) {
  return false;
}
#endif

template<class Status>
std::uint8_t mode_request(const Status &status) {
  if constexpr (control_interface && requires { status.rm3_mode_request; })
    return status.rm3_mode_request;
  return 0;
}
}  // namespace rm3::bridge
