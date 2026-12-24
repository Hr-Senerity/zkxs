#pragma once

#include "ranger_mini_sdk/core.hpp"
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <optional>
#include <utility>
#include <vector>

namespace rm3
{
// P08 display only. A missing sample is different from an actual 0% reading.
inline constexpr Time bms_timeout = 1500 * ms;
inline std::optional<int> bms_percent(const State &s, Time now, bool diagnostics_ok)
{
  if (!diagnostics_ok || !recent(now, s.battery_at, bms_timeout) ||
    s.soc < 0 || s.soc > 100)
  {
    return std::nullopt;
  }
  return s.soc;
}

// Optional voltage-curve cross-check. Never used as a fallback or for drive permission.
class BatteryEstimate
{
public:
  BatteryEstimate(std::vector<int64_t> mv, std::vector<int64_t> pct)
  : mv_(std::move(mv)), pct_(std::move(pct))
  {
    if (mv_.size() < 2 || mv_.size() != pct_.size() || mv_.front() <= 0 ||
      mv_.back() >= UINT16_MAX || pct_.front() != 0 || pct_.back() != 100)
    {
      return;
    }
    for (std::size_t i = 1; i < mv_.size(); ++i) {
      if (mv_[i] <= mv_[i - 1] || pct_[i] <= pct_[i - 1]) {
        return;
      }
    }
    configured_ = true;
  }

  bool configured() const {return configured_;}

  void reset()
  {
    sum_mv_ = 0;
    count_ = 0;
  }

  // One reading per accepted STATE sample. An invalid reading breaks the window.
  void observe(uint16_t mv, bool valid)
  {
    if (!configured_ || !valid || mv == 0 || mv == UINT16_MAX) {
      reset();
      return;
    }
    sum_mv_ += mv;
    ++count_;
  }

  std::optional<int> take_percent()
  {
    if (!count_) {return std::nullopt;}
    const double mean = static_cast<double>(sum_mv_) / count_;
    reset();
    if (mean <= mv_.front()) {return 0;}
    if (mean >= mv_.back()) {return 100;}
    const auto i = std::lower_bound(mv_.begin(), mv_.end(), mean) - mv_.begin();
    const double part = (mean - mv_[i - 1]) / (mv_[i] - mv_[i - 1]);
    return static_cast<int>(std::lround(pct_[i - 1] + part * (pct_[i] - pct_[i - 1])));
  }

private:
  std::vector<int64_t> mv_, pct_;
  bool configured_{false};
  uint64_t sum_mv_{0}, count_{0};
};
}
