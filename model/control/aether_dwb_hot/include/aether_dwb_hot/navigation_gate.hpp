#pragma once

#include <cmath>
#include <cstdint>

#include "aether_dwb_hot/retreat_limits.hpp"

namespace aether_dwb_hot
{
// Steady time bounds all windows. ROS stamps fence each action handoff.
class NavigationGate
{
public:
  enum class Phase {idle, follow, backup, waiting, conflict};
  enum class Output {ignore, forward, zero, fault};
  using Tick = std::int64_t;
  static constexpr Tick ms = 1000000;

  void reset(Tick stamp)
  {
    *this = {};
    floor_ = stamp;
  }

  Output fail()
  {
    if (failed_) {return Output::ignore;}
    failed_ = true;
    return Output::fault;
  }

  void beginStop(Tick now, Tick ros)
  {
    zero_ = now;
    zero_stamp_ = ros;
    still_ = still_stamp_ = settled_ = 0;
  }

  bool settled(Tick now) const {return settled_ && now - settled_ < 250 * ms;}

  void feedback(Tick now, Tick stamp, bool stopped)
  {
    if (previous_ && (now - previous_ >= 250 * ms || stamp - previous_stamp_ >= 250 * ms)) {
      still_ = still_stamp_ = settled_ = 0;
    }
    previous_ = now;
    previous_stamp_ = stamp;
    if (!zero_ || stamp <= zero_stamp_ || !stopped) {
      still_ = still_stamp_ = settled_ = 0;
    } else if (!still_) {
      still_ = now;
      still_stamp_ = stamp;
    } else if (stamp - still_stamp_ >= 150 * ms && now - still_ >= 150 * ms) {
      if (!settled_ && moving_ != Phase::idle) {floor_ = stamp;}
      settled_ = now;
    }
  }

  Output phase(Phase next, Tick now, Tick ros)
  {
    if (failed_) {return Output::ignore;}
    if (next == Phase::conflict || (next != Phase::idle && zero_ && now - zero_ >= 6000 * ms) ||
      (retreat_ && now - retreat_ >= 5500 * ms))
    {
      return fail();
    }
    if (next != phase_) {
      const auto old = phase_;
      next_zero_ = 0;
      phase_ = next;
      if (old == Phase::backup) {retreat_ = 0;}
      if (old == Phase::follow || old == Phase::backup) {
        handoff_ = moving_ != Phase::idle;
        if (next == Phase::waiting) {next_zero_ = now + 50 * ms;}
        floor_ = ros;
        return stop(now, ros);
      }
    }
    if (next == Phase::waiting && now >= next_zero_) {
      // Stick to the original cadence despite executor jitter. Skip missed slots.
      constexpr Tick period = 50 * ms;
      if (!next_zero_) {next_zero_ = now;}
      next_zero_ += ((now - next_zero_) / period + 1) * period;
      return stop(now, ros);
    }
    return Output::ignore;
  }

  bool freshPulse(Tick ros, Tick stamp)
  {
    if (stamp <= floor_ || stamp <= last_ || stamp > ros || ros - stamp >= 50000000) {
      return false;
    }
    last_ = stamp;
    return true;
  }

  Output command(Phase lane, Tick now, Tick ros, Tick stamp, double x, double y, double yaw,
    bool protected_arc)
  {
    if (failed_ || stamp <= floor_ || stamp <= last_ || stamp > ros ||
      ros - stamp >= 200 * ms) {return Output::ignore;}
    const bool zero = x == 0 && y == 0 && yaw == 0;
    if (lane != phase_) {
      if (zero || phase_ == Phase::idle) {return Output::ignore;}
      return fail();
    }
    last_ = stamp;
    if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(yaw)) {return fail();}
    if (zero) {return stop(now, ros);}
    const bool backup = lane == Phase::backup;
    if (backup) {
      if (x >= 0 || x < -retreat::straight_ceiling || y != 0 || yaw != 0) {return fail();}
    } else if (x < 0 && (!protected_arc || x < -retreat::ceiling - 1e-6 ||
      y != 0 || std::abs(yaw) > .16 + 1e-6))
    {
      return fail();
    }
    if (moving_ != Phase::idle && (handoff_ || moving_ != lane || reverse_ != (x < 0))) {
      if (!zero_) {return fail();}
      // Never queue a nonzero command across a stop. Wait for a fresh sample.
      if (!settled(now)) {return stop(now, ros);}
    }
    if (backup && !retreat_) {retreat_ = now;}
    moving_ = lane;
    reverse_ = x < 0;
    zero_ = still_ = still_stamp_ = settled_ = 0;
    handoff_ = false;
    return Output::forward;
  }

private:
  Output stop(Tick now, Tick ros)
  {
    if (!zero_) {
      beginStop(now, ros);
    }
    return Output::zero;
  }

  Phase phase_{Phase::idle}, moving_{Phase::idle};
  Tick previous_{}, previous_stamp_{};
  Tick last_{}, floor_{}, zero_{}, zero_stamp_{}, still_{}, still_stamp_{}, settled_{}, retreat_{}, next_zero_{};
  bool reverse_{}, failed_{}, handoff_{};
};
}
