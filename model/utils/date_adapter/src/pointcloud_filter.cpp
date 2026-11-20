#include "pointcloud_filter.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <functional>
#include <limits>
#include <stdexcept>
#include <unordered_set>

#include <sensor_msgs/msg/point_field.hpp>

namespace date_adapter
{
namespace
{

using sensor_msgs::msg::PointCloud2;
using sensor_msgs::msg::PointField;
using Voxel = std::array<std::int64_t, 3>;

struct VoxelHash
{
  std::size_t operator()(const Voxel & voxel) const
  {
    std::size_t hash = 0;
    for (const auto coordinate : voxel) {
      hash ^= std::hash<std::int64_t>{}(coordinate) + 0x9e3779b9U + (hash << 6) + (hash >> 2);
    }
    return hash;
  }
};

template<typename T>
T read_scalar(const std::uint8_t * data, bool swap_bytes)
{
  T value;
  if (swap_bytes) {
    std::reverse_copy(data, data + sizeof(T), reinterpret_cast<std::uint8_t *>(&value));
  } else {
    std::memcpy(&value, data, sizeof(T));
  }
  return value;
}

std::int64_t voxel_coordinate(double coordinate, double leaf_size)
{
  const double index = std::floor(coordinate / leaf_size);
  constexpr double limit = 0x1p63;
  if (index < -limit || index >= limit) {
    throw std::invalid_argument("Point coordinate exceeds the voxel index range");
  }
  return static_cast<std::int64_t>(index);
}

}  // namespace

PointCloudFilter::PointCloudFilter(PointCloudFilterOptions options)
: options_(options)
{
  for (std::size_t axis = 0; axis < options_.box_min.size(); ++axis) {
    const auto min = options_.box_min[axis];
    const auto max = options_.box_max[axis];
    if (!std::isfinite(min) || !std::isfinite(max) || min > max) {
      throw std::invalid_argument("Box bounds must be finite and min must be <= max on each axis");
    }
  }
  if (!std::isfinite(options_.leaf_size_m) || options_.leaf_size_m <= 0.0) {
    throw std::invalid_argument("voxel_filter.leaf_size_m must be finite and positive");
  }
}

PointCloud2 PointCloudFilter::apply(const PointCloud2 & input) const
{
  if (!options_.box_enabled && !options_.voxel_enabled) {
    return input;
  }

  const auto packed_row_size = std::uint64_t{input.width} * input.point_step;
  const auto input_size = std::uint64_t{input.height} * input.row_step;
  if (input.point_step == 0 || packed_row_size > input.row_step ||
    input_size != input.data.size())
  {
    throw std::invalid_argument("Invalid PointCloud2 point_step, row_step or data size");
  }

  std::array<const PointField *, 3> fields{};
  const std::array<const char *, 3> names{"x", "y", "z"};
  for (std::size_t axis = 0; axis < names.size(); ++axis) {
    for (const auto & field : input.fields) {
      if (field.name != names[axis]) {
        continue;
      }
      const auto size = field.datatype == PointField::FLOAT32 ? sizeof(float) : sizeof(double);
      if (fields[axis] || field.count != 1 ||
        (field.datatype != PointField::FLOAT32 && field.datatype != PointField::FLOAT64) ||
        std::uint64_t{field.offset} + size > input.point_step)
      {
        throw std::invalid_argument("Invalid or duplicate XYZ field in PointCloud2");
      }
      fields[axis] = &field;
    }
    if (!fields[axis]) {
      throw std::invalid_argument("PointCloud2 must contain x, y and z fields");
    }
  }

  const std::uint16_t one = 1;
  const bool host_big_endian = *reinterpret_cast<const std::uint8_t *>(&one) == 0;
  const bool swap_bytes = input.is_bigendian != host_big_endian;
  PointCloud2 output;
  output.header = input.header;
  output.height = 1;
  output.fields = input.fields;
  output.is_bigendian = input.is_bigendian;
  output.point_step = input.point_step;
  output.is_dense = input.is_dense;
  std::unordered_set<Voxel, VoxelHash> occupied;

  for (std::uint32_t row = 0; row < input.height; ++row) {
    for (std::uint32_t col = 0; col < input.width; ++col) {
      const auto * record = input.data.data() + std::size_t{row} * input.row_step +
        std::size_t{col} * input.point_step;
      std::array<double, 3> xyz;
      for (std::size_t axis = 0; axis < xyz.size(); ++axis) {
        const auto & field = *fields[axis];
        xyz[axis] = field.datatype == PointField::FLOAT32 ?
          read_scalar<float>(record + field.offset, swap_bytes) :
          read_scalar<double>(record + field.offset, swap_bytes);
      }
      if (!std::all_of(xyz.begin(), xyz.end(), [](double v) {return std::isfinite(v);})) {
        continue;
      }
      if (options_.box_enabled) {
        bool inside = true;
        for (std::size_t axis = 0; axis < xyz.size(); ++axis) {
          inside = inside && xyz[axis] >= options_.box_min[axis] &&
            xyz[axis] <= options_.box_max[axis];
        }
        if (inside != options_.keep_inside) {
          continue;
        }
      }
      if (options_.voxel_enabled) {
        const Voxel voxel{
          voxel_coordinate(xyz[0], options_.leaf_size_m),
          voxel_coordinate(xyz[1], options_.leaf_size_m),
          voxel_coordinate(xyz[2], options_.leaf_size_m)};
        if (!occupied.insert(voxel).second) {
          continue;
        }
      }
      if (output.data.size() > std::numeric_limits<std::uint32_t>::max() - input.point_step) {
        throw std::invalid_argument("Filtered PointCloud2 exceeds the row_step limit");
      }
      output.data.insert(output.data.end(), record, record + input.point_step);
      ++output.width;
    }
  }

  output.row_step = static_cast<std::uint32_t>(output.data.size());
  return output;
}

}  // namespace date_adapter
