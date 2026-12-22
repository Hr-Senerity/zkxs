#pragma once

#include <algorithm>
#include <cmath>

// Track 229, base_link coordinates, metres. Calibrated against four flush
// faces on 2026-12-17. These are distances from the origin, not half sizes.
// Match both padded Nav2 footprints. Apply the stand-off exactly once.
namespace zkxs_dwb_hot::body
{
inline constexpr double nose = .245, tail = .290, port = .200, starboard = .220;
inline constexpr double padding = .030;
inline constexpr double front = nose + padding, rear = tail + padding;
inline constexpr double left = port + padding, right = starboard + padding;

// Airy 96 has a 60 m rated range. XYZ is expressed relative to the sensor
// origin, not the optical centre (RX, RY, RZ offsets total < 5 cm).
// The map's clearing radius is not a validity bound on a raw range.
inline constexpr double airy_max_range = 60.05;
inline bool usableReturn(double squared_range)
{
  // Both comparisons are required. NaN, infinities and zero are not rays.
  return squared_range > 0. && squared_range <= airy_max_range * airy_max_range;
}

inline bool intrudes(double x, double y, double extension = 0.)
{
  // Include the boundary, accounting for float32 cloud coordinates.
  constexpr double eps = 1.e-7;
  return x >= -rear - extension - eps && x <= front + eps &&
         y >= -right - eps && y <= left + eps;
}

template<class Footprint>
bool matches(const Footprint & fp)
{
  if (fp.size() != 4) {return false;}
  unsigned int corners = 0;
  for (const auto & p : fp) {
    if (!(std::abs(p.x - (p.x > 0. ? front : -rear)) < 1.e-5 &&
          std::abs(p.y - (p.y > 0. ? left : -right)) < 1.e-5)) {return false;}
    corners |= 1u << ((p.x > 0. ? 2u : 0u) + (p.y > 0. ? 1u : 0u));
  }
  return corners == 15u;
}
}  // namespace zkxs_dwb_hot::body
