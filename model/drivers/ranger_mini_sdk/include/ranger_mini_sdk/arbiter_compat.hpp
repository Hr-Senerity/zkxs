#pragma once

#include "ranger_mini_sdk/core.hpp"
#include <algorithm>
#include <aether_velocity_arbiter/msg/arbiter_status.hpp>
#include <aether_velocity_arbiter/msg/drive_safety.hpp>

namespace rm3::bridge {
namespace msg = aether_velocity_arbiter::msg;

// The single physical body latch occupies the mandatory stop channel. There is
// no second independent source. Expose the physical inventory in diagnostics.
inline void map_stop(msg::DriveSafety &m, bool single_circuit, bool verified,
                     bool interrupted) {
  m.body_estop_config_known=single_circuit;
  m.body_estop_configured=m.body_estop_valid=m.body_estop=false;
  m.remote_estop_valid=single_circuit && verified && m.board_feedback &&
    m.board_online && m.state_fresh && m.chassis_fault_valid && !interrupted &&
    (m.emergency_stop || !m.chassis_fault);
  m.remote_estop=m.remote_estop_valid && m.emergency_stop;
}

// Track distinguishes healthy feedback from permission to drive.
struct FeedbackFlags {
  bool single_circuit, verified, live, interrupted, link_loss, blocked;
};
inline void map_feedback(msg::DriveSafety &m, const State &state, Time t,
                         const FeedbackFlags &flags) {
  map_stop(m,flags.single_circuit,flags.verified,flags.link_loss || flags.interrupted);
  m.healthy=flags.live && m.mode_valid && m.standstill_valid && m.remote_estop_valid &&
    !m.chassis_fault && !flags.blocked && state.feedback_ok(t);
}

// UInt8 is one-shot and has no epoch. Match its DDS source stamp to the
// LOCKED -> TELEOP handover only. Never relabel a cached mode for a later owner.
class ModeSession {
  using Status=msg::ArbiterStatus;
  Time idle_{},status_{},request_{},first_{};
  uint64_t floor_{},epoch_{};
  uint8_t selected_{};
 public:
  void invalidate() {
    floor_=std::max(floor_,epoch_);
    epoch_=0;
    selected_=0;
    idle_=request_=first_=0;
  }
  bool select(uint8_t wire,Time sent,Time now) {
    if ((wire!=0 && wire!=2) || selected_ || !idle_ || sent<=idle_ ||
        !recent(now,sent,motion_budget) || !recent(now,status_,motion_budget) ||
        (first_ && !recent(now,first_,motion_budget))) {
      invalidate();
      return false;
    }
    selected_=wire==0?1:2;  // Controller::step uses 0 for no validated request.
    request_=sent;
    return true;
  }
  uint8_t observe(const Status &s,Time stamp,Time now) {
    if (!recent(now,stamp,motion_budget) || stamp<=status_) {
      invalidate();
      return 0;
    }
    if (status_ && !recent(stamp,status_,motion_budget)) invalidate();
    status_=stamp;
    if (s.estop_active || s.estop_latched || !s.health_fresh || !s.drive_healthy) {
      invalidate();
      floor_=std::max(floor_,s.lease_epoch);
      return 0;
    }
    if (s.source==0 && s.state==Status::LOCKED) {
      // A gateway request and the Task grant travel over different topics.
      // The previous LOCKED epoch may still be on the wire during admission.
      // Once an epoch was bound, a lock always ends it, including same-epoch loss.
      if (epoch_ || s.lease_epoch!=floor_ || !recent(now,request_,motion_budget))
        invalidate();
      floor_=std::max(floor_,s.lease_epoch);
      if (s.standstill_confirmed) idle_=stamp;
      else invalidate();
      return 0;
    }
    if (s.source!=3 || !idle_ || s.lease_epoch<=floor_ ||
        s.state<Status::WAITING_FOR_STOP || s.state>Status::DRIVING ||
        (epoch_ && epoch_!=s.lease_epoch)) {
      invalidate();
      return 0;
    }
    if (!epoch_) {
      if (s.state==Status::DRIVING || !recent(stamp,idle_,motion_budget) ||
          (request_ && !recent(now,request_,motion_budget))) {
        invalidate();
        return 0;
      }
      epoch_=s.lease_epoch;
      first_=stamp;
    }
    if (!selected_ && (s.state==Status::DRIVING || !recent(now,first_,motion_budget)))
      invalidate();
    return selected_;
  }
};
}  // namespace rm3::bridge
