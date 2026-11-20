#pragma once

#include <array>
#include <cstdint>
#include <vector>

#include "geometry_msgs/msg/transform.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"

namespace zkxs_mola_grid
{
inline constexpr int8_t unknown = -1, free_cell = 0, occupied = 100;
using Cells = std::vector<int8_t>;
using Point = std::array<double, 3>;

struct Geometry
{
  int64_t width, height;
  double resolution, origin_x, origin_y;

  void validate() const;
  size_t size() const;
};

struct ScanLimits
{
  double min_height, max_height, min_range, marking_range, clearing_range;
  int64_t max_points, max_rays;

  void validate() const;
};

struct Evidence
{
  std::vector<size_t> free, occupied;
};

std::vector<Point> read_xyz(const sensor_msgs::msg::PointCloud2 & cloud, size_t max_points);
void transform_points(std::vector<Point> & points, const geometry_msgs::msg::Transform & transform);
Evidence scan_evidence(
  const Geometry & geometry, const ScanLimits & limits, const Point & origin,
  const std::vector<Point> & points);
}
