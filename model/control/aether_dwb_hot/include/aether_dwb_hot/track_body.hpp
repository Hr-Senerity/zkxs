#pragma once

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace rclcpp_lifecycle {class LifecycleNode;}

namespace aether_dwb_hot::body
{
// Distances from base_link to the four faces, before and after costmap padding.
struct Envelope
{
  double nose{}, tail{}, port{}, starboard{};
  double front{}, rear{}, left{}, right{};

  template<class Footprint>
  static Envelope from(const Footprint & fp, double padding)
  {
    if (fp.size() != 4 || !std::isfinite(padding) || padding < 0.) {
      throw std::invalid_argument("Expected rectangular Track footprint and nonnegative padding");
    }
    Envelope e;
    for (const auto & p : fp) {
      e.nose = std::max(e.nose, double(p.x));
      e.tail = std::max(e.tail, -double(p.x));
      e.port = std::max(e.port, double(p.y));
      e.starboard = std::max(e.starboard, -double(p.y));
    }
    e.front = e.nose;
    e.rear = e.tail;
    e.left = e.port;
    e.right = e.starboard;
    if (!e.matches(fp)) {
      throw std::invalid_argument("Track footprint must enclose base_link in perimeter order");
    }
    e.front += padding;
    e.rear += padding;
    e.left += padding;
    e.right += padding;
    // ArcRetreat's ray grid is bounded at +/-0.79 m in base coordinates.
    if (std::max({e.front, e.rear, e.left, e.right}) >= .79) {
      throw std::invalid_argument("Track footprint exceeds the observation grid");
    }
    return e;
  }

  template<class Footprint>
  bool matches(const Footprint & fp) const
  {
    if (fp.size() != 4 || !(front > 0. && rear > 0. && left > 0. && right > 0.)) {
      return false;
    }
    unsigned corners = 0, last = 0;
    for (const auto & p : fp) {
      if (!(std::abs(p.x - (p.x > 0. ? front : -rear)) < 1.e-5 &&
        std::abs(p.y - (p.y > 0. ? left : -right)) < 1.e-5)) {return false;}
      const unsigned corner = (p.x > 0. ? 2u : 0u) | (p.y > 0. ? 1u : 0u);
      if (corners && (corner ^ last) == 3u) {return false;}
      corners |= 1u << corner;
      last = corner;
    }
    return corners == 15u;
  }

  bool intrudes(double x, double y, double extension = 0.) const
  {
    constexpr double eps = 1.e-7;
    return x >= -rear - extension - eps && x <= front + eps &&
           y >= -right - eps && y <= left + eps;
  }
};

Envelope configured(rclcpp_lifecycle::LifecycleNode & node);

// Shared raw-return bound in metres, independent of the costmap clearing radius.
inline constexpr double max_return_range_m = 60.05;
inline bool usableReturn(double squared_range)
{
  // Both comparisons are required. NaN, infinities and zero are not rays.
  return squared_range > 0. && squared_range <= max_return_range_m * max_return_range_m;
}

}  // namespace aether_dwb_hot::body
