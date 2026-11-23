#include "zkxs_velocity_arbiter/arbiter.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace zkxs_velocity_arbiter
{
void Limits::validate() const
{
  if (authorization_timeout <= 0 || health_timeout <= 0 || command_timeout <= 0 ||
    guard_timeout <= 0 || max_future < 0 || stop_dwell <= 0 ||
    navigation_first_command_timeout <= 0 || vision_first_command_timeout <= 0)
  {
    throw std::invalid_argument("Invalid timing limits");
  }
  for (const auto speed : {max_forward, max_reverse, max_yaw, vision_forward, vision_reverse,
      vision_yaw, teleop_forward, teleop_reverse, teleop_yaw})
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

bool Arbiter::guard_clear(Time now) const
{
  if (source_ == Source::navigation) {
    return true;
  }
  return guard_ && fresh(*guard_, now, limits_.guard_timeout) &&
         (source_ == Source::vision ? vision_clear_ : teleop_clear_);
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
  armed_.reset();
  zero_.reset();
  stopped_since_.reset();
  velocity_ = {};
}

void Arbiter::check(Time now)
{
  if (latest_ros_ && now.ros < *latest_ros_) {
    health_.reset();
    guard_.reset();
    authorization_floor_ = now.ros;
    revoke("ROS_TIME_RESET");
  }
  latest_ros_ = now.ros;
  if (estop_latched_) {
    revoke("ESTOP_LATCHED");
  } else if (!health_fresh(now)) {
    revoke(health_ ? "HEALTH_TIMEOUT" : "HEALTH_UNAVAILABLE");
  } else if (!healthy_) {
    revoke("DRIVE_FAULT");
  } else if (authorization_ && !fresh(*authorization_, now, limits_.authorization_timeout)) {
    revoke("AUTHORIZATION_TIMEOUT");
  } else if (armed_ && !guard_clear(now)) {
    revoke("DIRECT_MOTION_BLOCKED");
  } else if (command_) {
    if (!fresh(*command_, now, limits_.command_timeout)) {
      revoke("COMMAND_TIMEOUT");
    }
  } else if (armed_) {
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
  uint8_t chassis_sources)
{
  check(now);
  const auto asserted = chassis_sources != 0 ? chassis_sources : estop ? 1 : 0;
  estop = estop || soft_estop_;
  // An assertion is fail-safe even if its timestamp is stale. Clearing requires a fresh sample.
  if (estop) {
    if (asserted & ~chassis_sources_) {
      estop_generation_ = std::max(estop_generation_ + 1, static_cast<uint64_t>(now.steady));
    }
    chassis_sources_ |= asserted;
    estop_active_ = true;
    estop_latched_ = true;
    revoke("ESTOP_LATCHED");
  } else if (!healthy) {
    healthy_ = false;
    revoke("DRIVE_FAULT");
  }
  const Sample sample{stamp, now.steady};
  if (!fresh(sample, now, limits_.health_timeout) || (health_ && stamp <= health_->stamp)) {
    return;
  }

  health_ = sample;
  chassis_sources_ = asserted;
  healthy_ = healthy;
  estop_active_ = estop;
  standstill_ = standstill;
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
  if (soft_estop_ == active) {
    return nullptr;
  }
  if (!active && !health_fresh(now)) {
    return "DRIVE_FEEDBACK_STALE";
  }
  soft_estop_ = active;
  estop_generation_ = std::max(estop_generation_ + 1, static_cast<uint64_t>(now.steady));
  estop_active_ = active || chassis_sources_ != 0;
  if (active) {
    estop_latched_ = true;
    revoke("ESTOP_LATCHED");
  }
  return nullptr;
}

void Arbiter::guard(Time now, Nanoseconds stamp, bool vision_clear, bool teleop_clear)
{
  check(now);
  const Sample sample{stamp, now.steady};
  if (!fresh(sample, now, limits_.guard_timeout) || (guard_ && stamp <= guard_->stamp)) {
    return;
  }
  guard_ = sample;
  vision_clear_ = vision_clear;
  teleop_clear_ = teleop_clear;
  check(now);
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

void Arbiter::command(Time now, Source source, const Command & input)
{
  check(now);
  const Sample sample{input.stamp, now.steady};
  if (!armed_ || source_ != source ||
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
  seen_sequence_ = true;
  last_sequence_ = input.sequence;
  command_ = sample;
  velocity_ = limit(input);
  state_ = State::driving;
  reason_ = "COMMAND_VALID";
}

bool Arbiter::reset_estop(Time now)
{
  return reset_estop_checked(now, std::nullopt) == nullptr;
}

const char * Arbiter::reset_estop_checked(Time now, std::optional<uint64_t> expected_generation)
{
  check(now);
  if (expected_generation && *expected_generation != estop_generation_) {
    return "STALE_REVISION";
  }
  if (!health_fresh(now)) {
    return "DRIVE_FEEDBACK_STALE";
  }
  if (estop_active_) {
    return "ESTOP_ACTIVE";
  }
  if (!estop_latched_) {
    return "ESTOP_NOT_LATCHED";
  }
  if (!healthy_) {
    return "DRIVE_UNAVAILABLE";
  }
  if (!standstill_) {
    return "WAITING_FOR_STANDSTILL";
  }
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
      health_->stamp - stopped_since_->stamp >= limits_.stop_dwell && guard_clear(now))
    {
      armed_ = Sample{now.ros, now.steady};
      state_ = State::waiting_for_command;
      reason_ = "WAITING_FOR_FRESH_COMMAND";
    }
  }
  return {velocity_, state_, source_, epoch_, estop_latched_, health_fresh(now), stopped(now),
    reason_, estop_generation_, estop_active_, healthy_};
}
}
