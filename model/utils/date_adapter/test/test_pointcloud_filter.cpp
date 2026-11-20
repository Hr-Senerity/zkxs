#include "pointcloud_filter.hpp"

#include <cstdint>
#include <cstring>
#include <initializer_list>
#include <limits>
#include <stdexcept>
#include <vector>

#include <gtest/gtest.h>
#include <sensor_msgs/msg/point_field.hpp>

namespace date_adapter
{
namespace
{

using sensor_msgs::msg::PointCloud2;
using sensor_msgs::msg::PointField;

constexpr std::uint32_t kPointStep = 32;

PointCloud2 make_cloud()
{
  PointCloud2 cloud;
  cloud.header.frame_id = "rslidar";
  cloud.header.stamp.sec = 20;
  cloud.header.stamp.nanosec = 345;
  cloud.width = 3;
  cloud.height = 2;
  cloud.point_step = kPointStep;
  cloud.row_step = cloud.width * cloud.point_step + 8;
  cloud.data.resize(cloud.height * cloud.row_step, 0xff);
  const auto field = [&cloud](const char * name, std::uint32_t offset, std::uint8_t datatype) {
      PointField entry;
      entry.name = name;
      entry.offset = offset;
      entry.datatype = datatype;
      entry.count = 1;
      cloud.fields.push_back(entry);
    };
  field("x", 0, PointField::FLOAT32);
  field("y", 4, PointField::FLOAT32);
  field("z", 8, PointField::FLOAT32);
  field("intensity", 12, PointField::FLOAT32);
  field("ring", 16, PointField::UINT16);
  field("timestamp", 20, PointField::FLOAT64);
  const std::array<float, 6> x{
    0.1f, 0.2f, -0.1f, 0.25f, 2.0f, std::numeric_limits<float>::quiet_NaN()};
  for (std::size_t index = 0; index < x.size(); ++index) {
    auto * record = cloud.data.data() + (index / cloud.width) * cloud.row_step +
      (index % cloud.width) * cloud.point_step;
    const float xyz[]{x[index], 0.0f, 0.0f};
    const float intensity = static_cast<float>(10 + index);
    const auto ring = static_cast<std::uint16_t>(5 + index);
    const double timestamp = 20.0 + 0.001 * index;
    std::memcpy(record, xyz, sizeof(xyz));
    std::memcpy(record + 12, &intensity, sizeof(intensity));
    std::memcpy(record + 16, &ring, sizeof(ring));
    std::memcpy(record + 20, &timestamp, sizeof(timestamp));
    record[31] = static_cast<std::uint8_t>(index);
  }
  return cloud;
}

void expect_records(
  const PointCloud2 & output, const PointCloud2 & input,
  std::initializer_list<std::size_t> indices)
{
  EXPECT_EQ(output.header, input.header);
  EXPECT_EQ(output.fields, input.fields);
  EXPECT_EQ(output.is_bigendian, input.is_bigendian);
  EXPECT_EQ(output.is_dense, input.is_dense);
  EXPECT_EQ(output.point_step, input.point_step);
  EXPECT_EQ(output.width, indices.size());
  EXPECT_EQ(output.height, 1u);
  EXPECT_EQ(output.row_step, indices.size() * input.point_step);

  std::vector<std::uint8_t> expected;
  for (const auto index : indices) {
    const auto record = input.data.begin() + (index / input.width) * input.row_step +
      (index % input.width) * input.point_step;
    expected.insert(expected.end(), record, record + input.point_step);
  }
  EXPECT_EQ(output.data, expected);
}

TEST(PointCloudFilter, DisabledPassesThroughOrganizedCloud)
{
  const auto input = make_cloud();
  EXPECT_EQ(PointCloudFilter(PointCloudFilterOptions{}).apply(input), input);
}

TEST(PointCloudFilter, KeepsOrExcludesInclusiveBoxAndDropsNan)
{
  const auto input = make_cloud();
  PointCloudFilterOptions options;
  options.box_enabled = true;
  options.box_min = {0.0, 0.0, 0.0};
  options.box_max = {0.25, 0.0, 0.0};
  expect_records(PointCloudFilter(options).apply(input), input, {0, 1, 3});
  options.keep_inside = false;
  expect_records(PointCloudFilter(options).apply(input), input, {2, 4});
}

TEST(PointCloudFilter, VoxelKeepsFirstRecordAndUsesFloorForNegativeCoordinates)
{
  auto input = make_cloud();
  input.height = 1;
  input.row_step -= 8;
  input.data.resize(input.row_step);
  PointCloudFilterOptions options;
  options.voxel_enabled = true;
  options.leaf_size_m = 1.0;
  expect_records(PointCloudFilter(options).apply(input), input, {0, 2});
}

TEST(PointCloudFilter, RunsBoxBeforeVoxelAndPreservesCompleteRecords)
{
  const auto input = make_cloud();
  PointCloudFilterOptions options;
  options.box_enabled = true;
  options.box_min[0] = 0.15;
  options.voxel_enabled = true;
  options.leaf_size_m = 1.0;
  expect_records(PointCloudFilter(options).apply(input), input, {1});
}

TEST(PointCloudFilter, RejectsInvalidParametersAndMalformedCloud)
{
  PointCloudFilterOptions options;
  options.box_min[2] = 5.0;
  EXPECT_THROW((PointCloudFilter{options}), std::invalid_argument);
  options = {};
  options.leaf_size_m = 0.0;
  EXPECT_THROW((PointCloudFilter{options}), std::invalid_argument);
  options = {};
  options.box_enabled = true;
  auto input = make_cloud();
  --input.row_step;
  EXPECT_THROW(PointCloudFilter(options).apply(input), std::invalid_argument);
}

}  // namespace
}  // namespace date_adapter
