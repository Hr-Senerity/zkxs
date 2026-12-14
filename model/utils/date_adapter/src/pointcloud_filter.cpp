#include "date_adapter/pointcloud_filter.hpp"
#include "date_adapter/pointcloud_records.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <functional>
#include <stdexcept>

namespace date_adapter
{
namespace
{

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

void PointCloudFilter::begin_frame()
{
  // Reuse buckets without allocating a node for every occupied voxel.
  used_ = 0;
  if (++frame_ == 0) {
    for (auto & slot : slots_) {
      slot.frame = 0;
    }
    frame_ = 1;
  }
  if (slots_.empty()) {
    slots_.resize(1024);
  }
}

bool PointCloudFilter::insert_voxel(const Voxel & voxel)
{
  // Power-of-two capacity, at most 2/3 full. Compare all three indices on
  // collision so the first input record in each voxel still wins.
  const auto mask = slots_.size() - 1;
  auto index = VoxelHash{}(voxel) & mask;
  while (slots_[index].frame == frame_) {
    if (slots_[index].voxel == voxel) {
      return false;
    }
    index = (index + 1) & mask;
  }
  if ((used_ + 1) * 3 > slots_.size() * 2) {
    std::vector<Slot> previous(slots_.size() * 2);
    previous.swap(slots_);
    used_ = 0;
    for (const auto & slot : previous) {
      if (slot.frame == frame_) {
        insert_voxel(slot.voxel);
      }
    }
    return insert_voxel(voxel);
  }
  slots_[index] = {voxel, frame_};
  ++used_;
  return true;
}

void PointCloudFilter::apply_in_place(PointCloud2 & cloud)
{
  if (!options_.box_enabled && !options_.voxel_enabled) {
    return;
  }

  validate_cloud_layout(cloud);
  const std::array<const PointField *, 3> fields{
    &find_float_field(cloud, "x"), &find_float_field(cloud, "y"), &find_float_field(cloud, "z")};
  const bool swap_bytes = needs_byte_swap(cloud);
  if (options_.voxel_enabled) {
    begin_frame();
  }
  PackedRecords packed(cloud);

  for (std::uint32_t row = 0; row < cloud.height; ++row) {
    for (std::uint32_t col = 0; col < cloud.width; ++col) {
      const auto read_offset = std::size_t{row} * cloud.row_step +
        std::size_t{col} * cloud.point_step;
      auto * record = cloud.data.data() + read_offset;
      std::array<double, 3> xyz;
      for (std::size_t axis = 0; axis < xyz.size(); ++axis) {
        xyz[axis] = read_field(record, *fields[axis], swap_bytes);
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
        if (!insert_voxel(voxel)) {
          continue;
        }
      }
      packed.retain(record);
    }
  }
  packed.finish();
}

}  // namespace date_adapter
