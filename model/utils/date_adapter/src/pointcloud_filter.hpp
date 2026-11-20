#pragma once

#include <array>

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
  sensor_msgs::msg::PointCloud2 apply(const sensor_msgs::msg::PointCloud2 & input) const;

private:
  PointCloudFilterOptions options_;
};

}  // namespace date_adapter
