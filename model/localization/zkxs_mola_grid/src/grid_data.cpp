#include "zkxs_mola_grid/grid_data.hpp"

#include <algorithm>
#include <bit>
#include <cmath>
#include <cstring>
#include <limits>
#include <stdexcept>

#include "tf2/LinearMath/Transform.hpp"

namespace zkxs_mola_grid
{
void Geometry::validate() const
{
  if (width < 1 || width > 2048 || height < 1 || height > 2048) {
    throw std::invalid_argument("Grid width and height must be between 1 and 2048 cells");
  }
  if (!std::isfinite(resolution) || resolution <= 0 || !std::isfinite(origin_x) ||
    !std::isfinite(origin_y))
  {
    throw std::invalid_argument("Grid resolution must be positive and grid geometry must be finite");
  }
}

size_t Geometry::size() const {return static_cast<size_t>(width * height);}

void ScanLimits::validate() const
{
  if (!std::isfinite(min_height) || !std::isfinite(max_height) || min_height > max_height ||
    !std::isfinite(min_range) || !std::isfinite(marking_range) || !std::isfinite(clearing_range) ||
    min_range < 0 || min_range >= std::min(marking_range, clearing_range) ||
    max_points < 1 || max_points > 200000 || max_rays < 1 || max_rays > 8192)
  {
    throw std::invalid_argument("Invalid height, range, point limit, or ray limit");
  }
}

namespace
{
template<typename T>
double read_number(const uint8_t * start, bool swap)
{
  std::array<uint8_t, sizeof(T)> bytes;
  std::memcpy(bytes.data(), start, bytes.size());
  if (swap) {
    std::reverse(bytes.begin(), bytes.end());
  }
  return std::bit_cast<T>(bytes);
}
}

std::vector<Point> read_xyz(const sensor_msgs::msg::PointCloud2 & cloud, size_t max_points)
{
  const auto count = static_cast<uint64_t>(cloud.width) * cloud.height;
  if (count == 0) {
    return {};
  }
  if (!cloud.point_step || cloud.row_step < static_cast<uint64_t>(cloud.width) * cloud.point_step ||
    cloud.data.size() < static_cast<uint64_t>(cloud.row_step) * cloud.height)
  {
    throw std::invalid_argument("Invalid PointCloud2 strides or data length");
  }

  using Field = sensor_msgs::msg::PointField;
  const std::array<std::string, 3> names{"x", "y", "z"};
  std::array<const Field *, 3> fields{};
  for (const auto & field : cloud.fields) {
    for (size_t axis = 0; axis < names.size(); ++axis) {
      if (field.name == names[axis]) {
        fields[axis] = &field;
      }
    }
  }
  for (size_t axis = 0; axis < names.size(); ++axis) {
    const auto * field = fields[axis];
    const size_t bytes = field && field->datatype == Field::FLOAT64 ? 8 : 4;
    if (!field || field->count != 1 ||
      (field->datatype != Field::FLOAT32 && field->datatype != Field::FLOAT64) ||
      static_cast<uint64_t>(field->offset) + bytes > cloud.point_step)
    {
      throw std::invalid_argument("PointCloud2 requires a valid floating-point " + names[axis] + " field");
    }
  }

  const bool swap = cloud.is_bigendian != (std::endian::native == std::endian::big);
  const auto stride = (count + max_points - 1) / max_points;
  std::vector<Point> points;
  points.reserve((count + stride - 1) / stride);
  for (uint64_t i = 0; i < count; i += stride) {
    const auto * record = cloud.data.data() + (i / cloud.width) * cloud.row_step +
      (i % cloud.width) * cloud.point_step;
    Point & point = points.emplace_back();
    for (size_t axis = 0; axis < names.size(); ++axis) {
      const auto & field = *fields[axis];
      point[axis] = field.datatype == Field::FLOAT64 ?
        read_number<double>(record + field.offset, swap) :
        read_number<float>(record + field.offset, swap);
    }
  }
  return points;
}

void transform_points(std::vector<Point> & points, const geometry_msgs::msg::Transform & transform)
{
  const auto & r = transform.rotation;
  const auto & p = transform.translation;
  tf2::Quaternion q(r.x, r.y, r.z, r.w);
  if (!(q.length2() > 0) || !std::isfinite(q.length2()) || !std::isfinite(p.x) ||
    !std::isfinite(p.y) || !std::isfinite(p.z))
  {
    throw std::invalid_argument("Invalid TF translation or quaternion");
  }
  const tf2::Transform tf(q.normalized(), tf2::Vector3(p.x, p.y, p.z));
  for (auto & point : points) {
    const auto mapped = tf * tf2::Vector3(point[0], point[1], point[2]);
    point = {mapped.x(), mapped.y(), mapped.z()};
  }
}

Evidence scan_evidence(
  const Geometry & geometry, const ScanLimits & limits, const Point & origin,
  const std::vector<Point> & points)
{
  const std::array<int, 2> size{static_cast<int>(geometry.width), static_cast<int>(geometry.height)};
  const std::array<double, 2> start{
    (origin[0] - geometry.origin_x) / geometry.resolution,
    (origin[1] - geometry.origin_y) / geometry.resolution};
  if (!(start[0] >= 0 && start[0] < size[0] && start[1] >= 0 && start[1] < size[1])) {
    return {};
  }
  const std::array<int, 2> start_cell{static_cast<int>(start[0]), static_cast<int>(start[1])};
  const auto index = [width = size[0]](int x, int y) {
      return static_cast<size_t>(y * width + x);
    };
  Evidence result;
  std::vector<bool> hits(geometry.size()), marked(geometry.size()), cleared(geometry.size());
  std::vector<std::array<int, 2>> ends;
  ends.reserve(points.size());
  for (const auto & p : points) {
    if (!std::isfinite(p[0]) || !std::isfinite(p[1]) ||
      !(p[2] >= limits.min_height && p[2] <= limits.max_height))
    {
      continue;
    }
    const double dx = p[0] - origin[0], dy = p[1] - origin[1];
    const double distance = std::hypot(dx, dy);
    if (!(distance > 0 && distance >= limits.min_range &&
      distance <= std::max(limits.marking_range, limits.clearing_range)))
    {
      continue;
    }
    const std::array<double, 2> delta{dx / geometry.resolution, dy / geometry.resolution};
    if (!std::isfinite(delta[0]) || !std::isfinite(delta[1])) {
      continue;
    }
    const double x = start[0] + delta[0], y = start[1] + delta[1];
    if (x >= 0 && x < size[0] && y >= 0 && y < size[1]) {
      const auto i = index(static_cast<int>(x), static_cast<int>(y));
      hits[i] = true;
      if (distance <= limits.marking_range && !marked[i]) {
        marked[i] = true;
        result.occupied.push_back(i);
      }
    }

    double scale = std::min(1.0, limits.clearing_range / distance);
    for (size_t axis = 0; axis < 2; ++axis) {
      if (delta[axis] != 0) {
        const int boundary = delta[axis] < 0 ? 0 : size[axis];
        scale = std::min(scale, (boundary - start[axis]) / delta[axis]);
      }
    }
    std::array<int, 2> end{};
    for (size_t axis = 0; axis < 2; ++axis) {
      const double cell = std::floor(start[axis] + delta[axis] * scale);
      end[axis] = static_cast<int>(std::clamp(cell, 0.0, static_cast<double>(size[axis] - 1)));
    }
    ends.push_back(end);
  }
  std::sort(ends.begin(), ends.end());
  ends.erase(std::unique(ends.begin(), ends.end()), ends.end());
  const auto stride = (ends.size() + limits.max_rays - 1) / limits.max_rays;
  for (size_t ray = 0; ray < ends.size(); ray += stride) {
    const auto & end = ends[ray];
    const int dx = end[0] - start_cell[0], dy = end[1] - start_cell[1];
    const int steps = std::max(std::abs(dx), std::abs(dy));
    const double step_x = static_cast<double>(dx) / std::max(steps, 1);
    const double step_y = static_cast<double>(dy) / std::max(steps, 1);
    for (int step = 0; step <= steps; ++step) {
      const auto i = index(
        start_cell[0] + static_cast<int>(std::nearbyint(step * step_x)),
        start_cell[1] + static_cast<int>(std::nearbyint(step * step_y)));
      if (hits[i]) {
        break;
      }
      if (!cleared[i]) {
        cleared[i] = true;
        result.free.push_back(i);
      }
    }
  }
  return result;
}
}
