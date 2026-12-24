#include "track_sdk/motion_limits.hpp"

#include <algorithm>
#include <cmath>
#include <iostream>
#include <limits>
#include <numbers>
#include <stdexcept>

int main()
{
  using track_sdk::MotionLimits;
  const MotionLimits limits(1, 0.6, 2, 450, 0.022, 0.403);
  const double wheel = 450 * 2 * std::numbers::pi * 0.022 / 60;
  constexpr double half = 0.403 / 2;
  const auto check = [](bool ok) {
      if (!ok) {throw std::runtime_error("unexpected SDK velocity");}
    };
  const auto verify = [&](double x, double z) {
      const auto cmd = limits.apply(x, z).value();
      const double v = cmd.forward, w = cmd.yaw;
      check(std::isfinite(v) && std::isfinite(w) && v <= 1 && v >= -0.6 && std::abs(w) <= 2);
      check(std::max(std::abs(v + half * w), std::abs(v - half * w)) <= wheel);
      const double scale = std::max({1.0, x, -x / 0.6, std::abs(z) / 2,
        std::abs(x + half * z) / wheel, std::abs(x - half * z) / wheel});
      check(std::abs(v - x / scale) < 3e-7 && std::abs(w - z / scale) < 4e-7);
    };
  for (int i = -50; i <= 50; ++i) {
    for (int j = -80; j <= 80; ++j) {verify(i / 10.0, j / 10.0);}
  }
  verify(0.9, 1.5);
  verify(-0.6, -2);
  verify(0, 10);
  check(limits.apply(20, 0)->forward == 1);
  check(limits.apply(0.25, -0.5)->forward == 0.25f);
  const auto huge = std::numeric_limits<double>::max();
  auto result = limits.apply(huge, -huge).value();
  check(result.forward > 0.85 && result.forward == -result.yaw);
  check(!limits.apply(std::nan(""), 0) && !limits.apply(0, INFINITY));
  check(limits.apply(0.125, 0)->forward == 0.125f);
  try {
    MotionLimits invalid(1, 0.6, 2, 450, 0, 0.403);
    return 1;
  } catch (const std::invalid_argument &) {}
  std::cout << "track limits: 16261 combinations and boundary cases passed\n";
}
