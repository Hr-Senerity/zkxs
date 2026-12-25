#include "aether_mola_grid/grid_data.hpp"

#include <algorithm>
#include <bit>
#include <cmath>
#include <cstring>
#include <limits>
#include <stdexcept>
#include <tuple>

#include "tf2/LinearMath/Transform.hpp"

namespace aether_mola_grid
{
void Geometry::validate() const
{
  if (width < 1 || width > max_grid_side || height < 1 || height > max_grid_side) {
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
constexpr int64_t growth_block = 64, edge_guard = 10, min_initial_padding = 20;
using Cell = std::array<int64_t, 2>;

double snap_integer(double value)
{
  const double rounded = std::round(value);
  return std::abs(value - rounded) <= 1e-8 ? rounded : value;
}

int64_t world_cell(double value)
{
  return static_cast<int64_t>(std::floor(snap_integer(value / live_resolution)));
}

double observed_range(const ScanLimits & limits, const Point & origin, const Point & point)
{
  if (!std::isfinite(point[0]) || !std::isfinite(point[1]) ||
    !(point[2] >= limits.min_height && point[2] <= limits.max_height))
  {
    return 0;
  }
  const double distance = std::hypot(point[0] - origin[0], point[1] - origin[1]);
  // A return beyond clearing_range still observes the path up to that limit.
  // Keep the true hit distance. Only the free ray and its grid extent are clipped.
  return std::isfinite(distance) && distance >= limits.min_range ? distance : 0;
}

// One-tenth of a span, rounded outward to a whole cell.
int64_t padding(int64_t cells) {return (cells + 9) / 10;}

std::pair<int64_t, int64_t> grow_axis(
  int64_t old_start, int64_t old_size, int64_t observed_start, int64_t observed_end)
{
  const int64_t old_end = old_start + old_size - 1;
  const auto start = std::min(old_start, observed_start);
  const auto end = std::max(old_end, observed_end);
  const auto needed = end - start + 1;
  if (needed > max_grid_side) {
    throw std::length_error("Live grid extent exceeds 2048 cells; preserving previous grid");
  }
  const auto block = [](int64_t cells) {
      return (std::max<int64_t>(0, cells) + growth_block - 1) / growth_block * growth_block;
    };
  const auto left = old_start - block(old_start + edge_guard - observed_start);
  const auto right = old_end + block(observed_end + edge_guard - old_end);
  const auto available = max_grid_side - needed;
  const auto extend_left = std::min(start - left, available);
  const auto extend_right = std::min(right - end, available - extend_left);
  return {start - extend_left, end + extend_right};
}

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

std::optional<Geometry> live_geometry(
  const std::optional<Geometry> & current, const ScanLimits & limits,
  const Point & origin, const std::vector<Point> & points)
{
  // Bound the absolute origin before converting meter coordinates to integer cells.
  if (!std::isfinite(origin[0]) || !std::isfinite(origin[1]) ||
    std::abs(origin[0]) > 1e6 || std::abs(origin[1]) > 1e6)
  {
    throw std::invalid_argument("Sensor origin outside dynamic grid coordinate bounds");
  }
  std::array<double, 2> minimum{origin[0], origin[1]}, maximum = minimum;
  const auto include = [&](size_t axis, double coordinate) {
      if (!std::isfinite(coordinate) || std::abs(coordinate) > 1e6) {
        throw std::length_error("Observed endpoint outside dynamic grid coordinate bounds");
      }
      minimum[axis] = std::min(minimum[axis], coordinate);
      maximum[axis] = std::max(maximum[axis], coordinate);
    };
  bool has_observation = false;
  for (const auto & point : points) {
    const double distance = observed_range(limits, origin, point);
    if (distance <= 0) {
      continue;
    }
    has_observation = true;
    const double scale = std::min(1.0, limits.clearing_range / distance);
    for (size_t axis = 0; axis < 2; ++axis) {
      include(axis, origin[axis] + (point[axis] - origin[axis]) * scale);
      if (distance <= limits.marking_range) {
        include(axis, point[axis]);
      }
    }
  }
  if (!has_observation) {
    return {};
  }
  Cell start{}, end{};
  for (size_t axis = 0; axis < 2; ++axis) {
    start[axis] = world_cell(minimum[axis]);
    end[axis] = world_cell(maximum[axis]);
    if (current) {
      const auto offset = world_cell(axis == 0 ? current->origin_x : current->origin_y);
      const auto size = axis == 0 ? current->width : current->height;
      std::tie(start[axis], end[axis]) = grow_axis(offset, size, start[axis], end[axis]);
    } else {
      const auto margin = std::max(min_initial_padding, static_cast<int64_t>(
          std::ceil(snap_integer((maximum[axis] - minimum[axis]) / live_resolution / 10.0))));
      start[axis] -= margin;
      end[axis] += margin;
    }
  }
  Geometry result{end[0] - start[0] + 1, end[1] - start[1] + 1, live_resolution,
    start[0] * live_resolution, start[1] * live_resolution};
  result.validate();
  return result;
}

Cells retain_cells(const Geometry & from, const Cells & cells, const Geometry & to)
{
  Cells result(to.size(), unknown);
  const auto dx = std::llround((from.origin_x - to.origin_x) / from.resolution);
  const auto dy = std::llround((from.origin_y - to.origin_y) / from.resolution);
  const auto left = std::max<int64_t>(0, dx);
  const auto right = std::min<int64_t>(to.width, dx + from.width);
  for (auto y = std::max<int64_t>(0, dy); y < std::min<int64_t>(to.height, dy + from.height); ++y) {
    if (left < right) {
      const auto first = cells.begin() + (y - dy) * from.width + left - dx;
      std::copy_n(first, right - left, result.begin() + y * to.width + left);
    }
  }
  return result;
}

std::pair<Geometry, Cells> archive_grid(const Geometry & geometry, const Cells & cells)
{
  Cell start{geometry.width, geometry.height}, end{-1, -1};
  for (int64_t y = 0; y < geometry.height; ++y) {
    for (int64_t x = 0; x < geometry.width; ++x) {
      if (cells[y * geometry.width + x] != unknown) {
        start = {std::min(start[0], x), std::min(start[1], y)};
        end = {std::max(end[0], x), std::max(end[1], y)};
      }
    }
  }
  if (end[0] < 0) {
    throw std::runtime_error("No observed cells to save");
  }
  for (size_t axis = 0; axis < 2; ++axis) {
    const auto margin = padding(end[axis] - start[axis] + 1);
    start[axis] -= margin;
    end[axis] += margin;
    if (end[axis] - start[axis] + 1 > max_grid_side) {
      throw std::length_error("Archive grid with 10% unknown padding exceeds 2048 cells");
    }
  }
  const Geometry result{end[0] - start[0] + 1, end[1] - start[1] + 1, geometry.resolution,
    geometry.origin_x + start[0] * geometry.resolution,
    geometry.origin_y + start[1] * geometry.resolution};
  return {result, retain_cells(geometry, cells, result)};
}

Evidence scan_evidence(
  const Geometry & geometry, const ScanLimits & limits, const Point & origin,
  const std::vector<Point> & points)
{
  const std::array<int, 2> size{static_cast<int>(geometry.width), static_cast<int>(geometry.height)};
  const std::array<double, 2> start{
    snap_integer((origin[0] - geometry.origin_x) / geometry.resolution),
    snap_integer((origin[1] - geometry.origin_y) / geometry.resolution)};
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
    const double distance = observed_range(limits, origin, p);
    const double dx = p[0] - origin[0], dy = p[1] - origin[1];
    if (distance <= 0) {
      continue;
    }
    const std::array<double, 2> delta{dx / geometry.resolution, dy / geometry.resolution};
    if (!std::isfinite(delta[0]) || !std::isfinite(delta[1])) {
      continue;
    }
    const double x = snap_integer(start[0] + delta[0]), y = snap_integer(start[1] + delta[1]);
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
      const double cell = std::floor(snap_integer(start[axis] + delta[axis] * scale));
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
