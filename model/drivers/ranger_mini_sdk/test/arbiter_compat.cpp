#include "ranger_mini_sdk/arbiter_compat.hpp"
#include <iostream>

namespace {
using namespace rm3::bridge;
struct Legacy {};
struct Request { std::uint8_t rm3_mode_request{}; };
struct Complete {
  std::uint8_t mode_handshake_version{}, current_control_mode{}, target_control_mode{};
  bool mode_switching{}, steering_aligned{}, mode_ready{};
  std::uint64_t mode_authorization_epoch{};
};
struct Truncated : Complete { std::uint32_t mode_authorization_epoch{}; };
static_assert(Handshake<Complete,Request,Request>);
static_assert(!Handshake<Legacy,Request,Request>);
static_assert(!Handshake<Complete,Legacy,Request>);
static_assert(!Handshake<Complete,Request,Legacy>);
static_assert(!Handshake<Truncated,Request,Request>);
}

int main() {
  using namespace rm3::bridge;
  msg::DriveSafety sample;
  if (sources_known(sample, true) || mode_request(Legacy{}) != 0) return 1;
  sample.board_feedback=sample.board_online=sample.state_fresh=true;
  sample.chassis_type="four_wheel_steering";
  sample.chassis_fault_valid=sample.body_estop_config_known=true;
  sample.body_estop_configured=sample.body_estop_valid=true;
  if (sources_known(sample,true) != control_interface) return 2;
  if (mode_request(Request{2}) != (control_interface ? 2 : 0)) return 3;
  sample.state_fresh=false;
  if (sources_known(sample,true)) return 4;
  sample.state_fresh=true;
  sample.emergency_stop=true;
  if (sources_known(sample,true)) return 5;
  std::cout << "PASS RM3 interface: "
            << (control_interface ? "extended" : "feedback only") << '\n';
}
