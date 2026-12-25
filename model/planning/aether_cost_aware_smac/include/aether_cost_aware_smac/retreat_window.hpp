#pragma once
#include <algorithm>
#include <cmath>
#include <nav2_costmap_2d/costmap_2d.hpp>
#include <vector>

namespace aether_cost_aware_smac::retreat {
// Envelope, not a requested endpoint. Keep both live checks and 4 cm
// of observation beyond the selected stopping point.
inline constexpr double maxLength = .30;
inline constexpr double minLength = .085;
inline constexpr double reserve = .04;
inline constexpr double maxTurn = .40;
inline constexpr double maxCurvature = 1.55;
inline constexpr double stepLength = .02;
inline constexpr double maxReach = maxLength + reserve + .025;
struct Point {
  double x, y, yaw;
};
// The base_link origin need not be the centre of the padded rectangle.
struct Box {
  double front{}, rear{}, left{}, right{};
  template<class Footprint>
  explicit Box(const Footprint & fp) {
    for (const auto & p : fp) {
      if (!(std::isfinite(p.x) && std::isfinite(p.y))) {front = 0.; return;}
      front = std::max(front, p.x);
      rear = std::max(rear, -p.x);
      left = std::max(left, p.y);
      right = std::max(right, -p.y);
    }
  }
  bool valid() const {
    return front > 0. && rear > 0. && left > 0. && right > 0. &&
           std::max(front, rear) < .5 && std::max(left, right) < .4;
  }
  double dx() const {return .5 * (front - rear);}
  double dy() const {return .5 * (left - right);}
  double hx() const {return .5 * (front + rear);}
  double hy() const {return .5 * (left + right);}
};

// Cache whole occupied and unknown cells in the reachable area. Test the four
// separating axes against each actual cell square. The old coarse sampling
// added a second half-diagonal and made exterior cells act like contacts.
class Window {
 public:
  template <class Pose, class Footprint>
  Window(nav2_costmap_2d::Costmap2D & grid, const Pose & start, const Footprint & fp)
    : g(grid), origin{start.x, start.y, start.yaw}, box(fp), h(.5 * g.getResolution()),
      c(std::cos(start.yaw)), s(std::sin(start.yaw)) {
    if (!box.valid() || !finite(origin) || !(h > 0. && h <= .03)) return;
    unsigned int a, b, d, e;
    const double r = std::hypot(std::max(box.front, box.rear), std::max(box.left, box.right))
                     + maxReach + 3. * h;
    if (!g.worldToMap(origin.x - r, origin.y - r, a, b) ||
        !g.worldToMap(origin.x + r, origin.y + r, d, e)) return;
    for (auto j = b; j <= e; ++j) {
      for (auto i = a; i <= d; ++i) {
        const auto cost = g.getCost(i, j);
        if (cost < 254) continue;
        double x, y;
        g.mapToWorld(i, j, x, y);
        cells.push_back({x, y, cost == 255});
        // A nearby front can affect scoring, never exempt it from collision tests.
        const double near = (x - start.x) * c + (y - start.y) * s - h * (std::abs(c) + std::abs(s));
        const double side = -(x - start.x) * s + (y - start.y) * c;
        if (cost == 254 && near > box.front && near <= box.front + 2. * h &&
            side >= -box.right && side <= box.left) active = true;
      }
    }
    ready = true;
    ready = clear(origin);
  }
  bool engaged() const {return ready && active;}
  template <class Pose>
  bool clear(const Pose & q) const {
    unsigned int i, j;
    if (!ready || !finite(q) || std::hypot(q.x - origin.x, q.y - origin.y) > maxReach ||
        !g.worldToMap(q.x, q.y, i, j) || g.getCost(i, j) >= 253) return false;
    const double a = std::cos(q.yaw), b = std::sin(q.yaw);
    const double u = std::abs(a), v = std::abs(b), r = h * (u + v);
    const double x = q.x + a * box.dx() - b * box.dy();
    const double y = q.y + b * box.dx() + a * box.dy();
    for (const auto & cell : cells) {
      const double dx = cell.x - x, dy = cell.y - y;
      // Keep a conservative guard on unobserved space.
      const double extra = cell.unknown ? 1.42 * h + .006 : 0.;
      const double l = box.hx() + extra, w = box.hy() + extra;
      if (std::abs(dx) <= l * u + w * v + h + 1.e-8 &&
          std::abs(dy) <= l * v + w * u + h + 1.e-8 &&
          std::abs(a * dx + b * dy) <= l + r + 1.e-8 &&
          std::abs(a * dy - b * dx) <= w + r + 1.e-8) return false;
    }
    return true;
  }
  template <class Pose>
  bool advance(const Pose & q, double & previous) const {
    if (!clear(q)) return false;
    const double angle = q.yaw - origin.yaw;
    const double support = (q.x - origin.x) * c + (q.y - origin.y) * s +
      box.front * (std::cos(angle) - 1.) +
      std::max(box.left, box.right) * std::abs(std::sin(angle));
    if (std::abs(std::remainder(angle, 6.283185307179586)) > maxTurn + maxCurvature * reserve + .025 ||
        support > previous + 1.e-7) return false;
    previous = std::min(previous, support);
    return true;
  }
 private:
  template <class Pose>
  static bool finite(const Pose & q) {
    return std::isfinite(q.x) && std::isfinite(q.y) && std::isfinite(q.yaw);
  }
  nav2_costmap_2d::Costmap2D & g;
  Point origin;
  Box box;
  double h, c, s;
  struct Cell {double x, y; bool unknown;};
  std::vector<Cell> cells;
  bool active{false}, ready{false};
};
}  // namespace aether_cost_aware_smac::retreat
