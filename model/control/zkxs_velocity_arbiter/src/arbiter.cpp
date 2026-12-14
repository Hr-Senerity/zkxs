#include "zkxs_velocity_arbiter/arbiter.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string_view>

namespace zkxs_velocity_arbiter
{
namespace
{
constexpr Nanoseconds navigation_pause_limit = 6000000000LL;
constexpr Nanoseconds retreat_limit = 5500000000LL;
constexpr double retreat_speed_limit = 0.06;
}

void Limits::validate() const
{
  if (authorization_timeout <= 0 || health_timeout <= 0 || command_timeout <= 0 ||
    max_future < 0 || stop_dwell <= 0 ||
    navigation_first_command_timeout <= 0 || vision_first_command_timeout <= 0)
  {
    throw std::invalid_argument("Invalid timing limits");
  }
  for (const auto speed : {max_forward, max_reverse, max_yaw, vision_forward, vision_reverse,
      vision_yaw, teleop_forward, teleop_reverse, teleop_yaw, planned_reverse_speed,
      planned_reverse_yaw})
  {
    if (!std::isfinite(speed) || speed < 0) {
      throw std::invalid_argument("Velocity limits must be finite and nonnegative");
    }
  }
}

Arbiter::Arbiter(Limits limits) : limits_(limits) {limits_.validate();}

bool Arbiter::fresh(const Sample & sample, Time now, Nanoseconds timeout) const
{
  return sample.stamp > 0 && now.ros > 0 &&
         now.ros - sample.stamp >= -limits_.max_future &&
         now.ros - sample.stamp < timeout && now.steady >= sample.received &&
         now.steady - sample.received < timeout;
}

bool Arbiter::health_fresh(Time now) const
{
  return health_ && fresh(*health_, now, limits_.health_timeout);
}

bool Arbiter::stopped(Time now) const
{
  return health_fresh(now) && healthy_ && !estop_active_ && standstill_;
}

void Arbiter::revoke(const char * reason)
{
  state_ = State::locked;
  source_ = Source::none;
  reason_ = reason;
  authorization_.reset();
  command_.reset();
  navigation_stop_at_.reset();
  recovery_started_at_.reset();
  armed_.reset();
  zero_.reset();
  stopped_since_.reset();
  velocity_ = {};
}

void Arbiter::wait_after_navigation_stop()
{
  command_.reset();
  armed_.reset();
  zero_.reset();
  stopped_since_.reset();
  velocity_ = {};
  state_ = State::waiting_for_stop;
  reason_ = "WAITING_FOR_POST_ZERO_STANDSTILL";
}

void Arbiter::check(Time now)
{
  if (latest_ros_ && now.ros < *latest_ros_) {
    health_.reset();
    authorization_floor_ = now.ros;
    revoke("ROS_TIME_RESET");
  }
  latest_ros_ = now.ros;
  if (estop_latched_) {
    revoke("ESTOP_LATCHED");
  } else if (!health_fresh(now)) {
    revoke(health_ ? "HEALTH_TIMEOUT" : "HEALTH_UNAVAILABLE");
  } else if (!healthy_) {
    revoke(parking_healthy_ ? "NO_AUTHORIZATION" : "DRIVE_FAULT");
  } else if (authorization_ && !fresh(*authorization_, now, limits_.authorization_timeout)) {
    revoke("AUTHORIZATION_TIMEOUT");
  } else if (navigation_stop_at_ && now.steady - *navigation_stop_at_ >= navigation_pause_limit)
  {
    revoke("NAVIGATION_STOP_TIMEOUT");
  } else if (recovery_started_at_ && !navigation_stop_at_ &&
    now.steady - *recovery_started_at_ >= retreat_limit)
  {
    revoke("NAVIGATION_RETREAT_TIMEOUT");
  } else if (command_) {
    if (!fresh(*command_, now, limits_.command_timeout)) {
      if (source_ != Source::navigation || !navigation_stop_at_) {
        revoke("COMMAND_TIMEOUT");
        return;
      }
      // Nav2 publishes zero before waiting for a recovery action or replanning.
      // Reuse the stop-confirmation handshake before accepting another velocity.
      wait_after_navigation_stop();
    }
  } else if (armed_ && !navigation_stop_at_) {
    if (source_ == Source::teleop) {
      if (!fresh(*armed_, now, limits_.command_timeout)) {
        revoke("COMMAND_TIMEOUT");
      }
    } else {
      const auto timeout = source_ == Source::navigation ?
        limits_.navigation_first_command_timeout : limits_.vision_first_command_timeout;
      if (now.steady - armed_->received >= timeout) {
        revoke("FIRST_COMMAND_TIMEOUT");
      }
    }
  }
}

void Arbiter::health(Time now, Nanoseconds stamp, bool healthy, bool estop, bool standstill,
  uint8_t chassis_sources, bool automatic, bool local_reset, bool parking)
{
  check(now);
  const auto asserted = chassis_sources != 0 ? chassis_sources : estop ? 1 : 0;
  const bool motion_healthy = healthy && automatic && !parking;
  const bool parking_healthy = healthy && parking && !automatic;
  // A conflicting report may invalidate PARK, but only a newer valid sample can confirm it.
  if (!parking_healthy) {
    parking_healthy_ = false;
  } else if (!standstill) {
    standstill_ = false;
  }
  // Local release must never clear an inherited AUTO or app stop.
  if (automatic || !healthy || soft_estop_ || !health_fresh(now) || parking != local_parking_) {
    local_latch_ = false;
  }
  estop = estop || asserted || soft_estop_;
  // An assertion is fail-safe even if its timestamp is stale. Clearing requires a fresh sample.
  if (estop) {
    if (asserted & ~chassis_sources_) {
      estop_generation_ = std::max(estop_generation_ + 1, static_cast<uint64_t>(now.steady));
    }
    if (!estop_latched_ && asserted && !automatic && healthy && !soft_estop_ &&
      fresh({stamp, now.steady}, now, limits_.health_timeout) && (!health_ || stamp > health_->stamp))
    {
      local_latch_ = true;
      local_parking_ = parking;
    }
    chassis_sources_ |= asserted;
    estop_active_ = true;
    estop_latched_ = true;
    revoke("ESTOP_LATCHED");
  } else if (!motion_healthy) {
    healthy_ = false;
    revoke("DRIVE_FAULT");
  }
  const Sample sample{stamp, now.steady};
  if (!fresh(sample, now, limits_.health_timeout) || (health_ && stamp <= health_->stamp)) {
    return;
  }

  health_ = sample;
  chassis_sources_ = asserted;
  healthy_ = motion_healthy;
  parking_healthy_ = parking_healthy;
  reset_healthy_ = healthy;
  estop_active_ = estop;
  standstill_ = standstill;
  if (local_latch_ && local_reset && !automatic && !estop && standstill) {
    reset_estop_checked(now, estop_generation_);
  }
  // This sample resolves drive feedback faults. The revoked epoch stays fenced.
  const std::string_view reason(reason_);
  if ((healthy_ || parking_healthy_) && !estop_active_ && !estop_latched_ && state_ == State::locked &&
    !authorization_ && source_ == Source::none &&
    (reason == "DRIVE_FAULT" || reason == "HEALTH_TIMEOUT" || reason == "HEALTH_UNAVAILABLE"))
  {
    reason_ = "NO_AUTHORIZATION";
  }
  if (!stopped(now) || !zero_ || stamp <= zero_->stamp) {
    stopped_since_.reset();
  } else if (!stopped_since_) {
    stopped_since_ = sample;
  }
}

const char * Arbiter::set_soft_estop(Time now, bool active, uint64_t expected_generation)
{
  check(now);
  if (expected_generation != estop_generation_) {
    return "STALE_REVISION";
  }
  if (!active) {return "RESET_REQUIRED";}
  // A second press fences a delayed reset even if already stopped.
  local_latch_ = false;
  soft_estop_ = active;
  estop_generation_ = std::max(estop_generation_ + 1, static_cast<uint64_t>(now.steady));
  estop_active_ = active || chassis_sources_ != 0;
  if (active) {
    estop_latched_ = true;
    revoke("ESTOP_LATCHED");
  }
  return nullptr;
}

void Arbiter::authorize(Time now, Nanoseconds stamp, uint64_t epoch, Source source, bool handoff_complete)
{
  check(now);
  const Sample sample{stamp, now.steady};
  if (source > Source::teleop || epoch == 0 || epoch < epoch_ || stamp <= authorization_floor_ ||
    !fresh(sample, now, limits_.authorization_timeout))
  {
    return;
  }
  if (epoch == epoch_) {
    if (!authorization_ || stamp <= authorization_->stamp) {
      return;
    }
    if (source != source_ || (armed_ && !handoff_complete)) {
      revoke("AUTHORIZATION_CONFLICT");
      return;
    }
    authorization_ = sample;
    handoff_complete_ = handoff_complete;
    return;
  }

  // Consume the new epoch even while locked, so repeating it cannot rearm after recovery.
  epoch_ = epoch;
  if (estop_latched_ || !health_fresh(now) || !healthy_) {
    return;
  }
  revoke("NO_AUTHORIZATION");
  if (source == Source::none) {
    return;
  }
  source_ = source;
  authorization_ = sample;
  handoff_complete_ = handoff_complete;
  state_ = State::waiting_for_stop;
  reason_ = "WAITING_FOR_POST_ZERO_STANDSTILL";
  seen_sequence_ = false;
}

Velocity Arbiter::limit(const Command & input) const
{
  double forward = limits_.max_forward;
  double reverse = limits_.max_reverse;
  double yaw = limits_.max_yaw;
  if (source_ == Source::vision) {
    forward = std::min(forward, limits_.vision_forward);
    reverse = std::min(reverse, limits_.vision_reverse);
    yaw = std::min(yaw, limits_.vision_yaw);
  } else if (source_ == Source::teleop) {
    forward = std::min(forward, limits_.teleop_forward);
    reverse = std::min(reverse, limits_.teleop_reverse);
    yaw = std::min(yaw, limits_.teleop_yaw);
  }
  return {std::clamp(input.twist[0], -reverse, forward), std::clamp(input.twist[5], -yaw, yaw)};
}

void Arbiter::command(Time now, Source source, const Command & input, NavigationCommand navigation)
{
  check(now);
  const bool recovery = navigation == NavigationCommand::recovery;
  const bool planned = navigation == NavigationCommand::planned;
  const Sample sample{input.stamp, now.steady};
  if (!armed_ || source_ != source || ((recovery || planned) && source != Source::navigation) ||
    !fresh(sample, now, limits_.command_timeout) || input.stamp <= armed_->stamp ||
    (command_ && input.stamp <= command_->stamp))
  {
    return;
  }
  if (source != Source::navigation &&
    (input.epoch != epoch_ || input.sequence == 0 || (seen_sequence_ && input.sequence <= last_sequence_)))
  {
    return;
  }
  if (!input.frame_valid ||
    !std::ranges::all_of(input.twist, [](double value) {return std::isfinite(value);}) ||
    std::ranges::any_of(input.twist.begin() + 1, input.twist.end() - 1,
      [](double value) {return value != 0;}) || (source == Source::teleop && !input.deadman))
  {
    revoke("INVALID_COMMAND_OR_DEADMAN_RELEASED");
    return;
  }
  const bool zero = input.twist[0] == 0.0 && input.twist[5] == 0.0;
  if (source == Source::navigation) {
    if (recovery && zero && state_ == State::waiting_for_command) {
      // The guarded action can publish zero while confirming its starting pose.
      return;
    }
    if (recovery && !zero) {
      if (input.twist[0] >= 0.0 || input.twist[0] < -retreat_speed_limit || input.twist[5] != 0.0) {
        revoke("INVALID_NAVIGATION_RETREAT");
        return;
      }
      if (!recovery_started_at_ && (state_ != State::waiting_for_command || !stopped(now))) {
        return;
      }
      recovery_started_at_ = recovery_started_at_.value_or(sample.received);
    } else if (!recovery && !zero) {
      if (input.twist[0] < 0.0 && !planned) {
        revoke("UNGUARDED_NAVIGATION_REVERSE");
        return;
      }
      if (recovery_started_at_) {
        return;
      }
      if (planned && input.twist[0] < 0.0 &&
        (input.twist[0] < -std::min(limits_.planned_reverse_speed, limits_.max_reverse) - 1e-6 ||
        std::abs(input.twist[5]) > std::min(limits_.planned_reverse_yaw, limits_.max_yaw) + 1e-6))
      {
        revoke("INVALID_PLANNED_NAVIGATION_REVERSE");
        return;
      }
      if (planned && velocity_.forward * input.twist[0] < 0.0) {
        revoke("NAVIGATION_DIRECTION_CHANGE_WITHOUT_ZERO");
        return;
      }
    }
  }
  seen_sequence_ = true;
  last_sequence_ = input.sequence;
  command_ = sample;
  if (source == Source::navigation) {
    if (zero) {
      navigation_stop_at_ = navigation_stop_at_.value_or(sample.received);
      if (recovery_started_at_ || (recovery && state_ == State::driving)) {
        wait_after_navigation_stop();
        return;
      }
    } else {
      navigation_stop_at_.reset();
    }
  }
  velocity_ = limit(input);
  state_ = State::driving;
  reason_ = "COMMAND_VALID";
}

bool Arbiter::reset_estop(Time now)
{
  return reset_estop_checked(now, std::nullopt) == nullptr;
}

const char * Arbiter::reset_estop_checked(Time now,
  std::optional<uint64_t> expected_generation, bool clear_app_soft)
{
  check(now);
  if (expected_generation && *expected_generation != estop_generation_) {
    return "STALE_REVISION";
  }
  if (!health_fresh(now)) {
    return "DRIVE_FEEDBACK_STALE";
  }
  if (chassis_sources_ || (estop_active_ && !(clear_app_soft && soft_estop_))) {
    return "ESTOP_ACTIVE";
  }
  if (!estop_latched_) {
    return "ESTOP_NOT_LATCHED";
  }
  if (!reset_healthy_) {
    return "DRIVE_UNAVAILABLE";
  }
  if (!standstill_) {
    return "WAITING_FOR_STANDSTILL";
  }
  if (soft_estop_) {
    soft_estop_ = false;
    estop_active_ = false;
    estop_generation_ = std::max(estop_generation_ + 1, static_cast<uint64_t>(now.steady));
  }
  local_latch_ = false;
  estop_latched_ = false;
  authorization_floor_ = now.ros;
  revoke("ESTOP_RESET_WAITING_FOR_NEW_AUTHORIZATION");
  return nullptr;
}

Output Arbiter::tick(Time now)
{
  check(now);
  if (state_ == State::waiting_for_stop) {
    if (!zero_) {
      zero_ = Sample{now.ros, now.steady};
    }
    if (handoff_complete_ && stopped_since_ && stopped(now) &&
      health_->received - stopped_since_->received >= limits_.stop_dwell &&
      health_->stamp - stopped_since_->stamp >= limits_.stop_dwell)
    {
      armed_ = Sample{now.ros, now.steady};
      recovery_started_at_.reset();
      state_ = State::waiting_for_command;
      reason_ = "WAITING_FOR_FRESH_COMMAND";
    }
  }
  // PARK supplies static map jobs with feedback only. stopped() remains AUTO-only for handoff.
  const bool parked = parking_healthy_ && health_fresh(now) && standstill_ &&
    !estop_active_ && !estop_latched_ && state_ == State::locked && source_ == Source::none;
  return {velocity_, state_, source_, epoch_, estop_latched_, health_fresh(now), stopped(now) || parked,
    reason_, estop_generation_, estop_active_, healthy_};
}
}
