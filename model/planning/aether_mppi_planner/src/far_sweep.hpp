#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <numbers>

#include "aether_dwb_hot/track_body.hpp"

namespace aether_mppi_planner
{
// For a scan with only distant returns, test the newly swept shell in
// current base coordinates. A return behind the vehicle or above the sweep
// cannot stand in for front visibility. No observations survive a new scan.
class FarSweep
{
public:
  void reset(double x, double y, double z)
  {
    ox_ = x;
    oy_ = y;
    oz_ = z;
    observed_.fill(0.);
  }

  // Direction vector from the acquisition origin to a checked endpoint,
  // expressed in the current base frame. Keep only the part of the ray
  // inside the existing collision height band.
  void observe(double dx, double dy, double dz)
  {
    if (!(oz_ >= .05 && oz_ <= .50)) {return;}
    const double horizontal = std::sqrt(dx * dx + dy * dy);
    if (!(horizontal > .04)) {return;}
    double reach = horizontal - .04;
    if (dz > 0.) {reach = std::min(reach, horizontal * (.50 - oz_) / dz);}
    if (dz < 0.) {reach = std::min(reach, horizontal * (.05 - oz_) / dz);}
    auto & seen = observed_[sector(dx, dy)];
    seen = std::max(seen, reach);
  }

  bool covers(const aether_dwb_hot::body::Envelope & b, double x, double y, double heading) const
  {
    const double c = std::cos(heading), s = std::sin(heading);
    const auto visible = [&](double px, double py) {
        const double qx = x + c * px - s * py, qy = y + s * px + c * py;
        if (b.intrudes(qx, qy)) {return true;}
        const double dx = qx - ox_, dy = qy - oy_;
        const double seen = observed_[sector(dx, dy)];
        return seen > 0. && dx * dx + dy * dy <= seen * seen;
      };
    // Sample all four edges at <= 1 cm, including the swinging rear corners.
    const int n = int(std::ceil(100. * std::max(b.front + b.rear, b.left + b.right)));
    for (int i = 0; i <= n; ++i) {
      const double a = double(i) / n;
      const double u = -b.rear + a * (b.front + b.rear);
      const double v = -b.right + a * (b.left + b.right);
      if (!visible(b.front, v) || !visible(-b.rear, v) ||
        !visible(u, b.left) || !visible(u, -b.right)) {return false;}
    }
    return true;
  }

private:
  static constexpr int sectors = 120;  // three degrees per sector
  static int sector(double x, double y)
  {
    return (int(std::lround(std::atan2(y, x) * (sectors / (2. * std::numbers::pi)))) +
           sectors) % sectors;
  }
  double ox_{}, oy_{}, oz_{};
  std::array<double, sectors> observed_{};
};
}  // namespace aether_mppi_planner
