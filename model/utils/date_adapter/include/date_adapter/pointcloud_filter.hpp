#pragma once

#include <array>
#include <cstdint>
#include <vector>

#include <sensor_msgs/msg/point_cloud2.hpp>

namespace date_adapter
{

struct PointCloudFilterOptions
{
  bool box_enabled = false;
  bool keep_inside = true;
  std::array<double, 3> box_min{-1.0, -1.0, -1.0};
  std::array<double, 3> box_max{1.0, 1.0, 1.0};
  bool voxel_enabled = false;
  double leaf_size_m = 0.1;
};

class PointCloudFilter
{
public:
  explicit PointCloudFilter(PointCloudFilterOptions options);
  const PointCloudFilterOptions & options() const {return options_;}
  // The filter owns reusable scratch space. Use one instance per processing thread.
  void apply_in_place(sensor_msgs::msg::PointCloud2 & cloud);

private:
  using Voxel = std::array<std::int64_t, 3>;
  struct Slot
  {
    Voxel voxel{};
    std::uint32_t frame = 0;
  };
  void begin_frame();
  bool insert_voxel(const Voxel & voxel);

  PointCloudFilterOptions options_;
  std::vector<Slot> slots_;
  std::size_t used_ = 0;
  std::uint32_t frame_ = 0;
};

}  // namespace date_adapter
