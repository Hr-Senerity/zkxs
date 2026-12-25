#include "date_adapter/pointcloud_filter.hpp"

#include <algorithm>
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
  cloud.header.frame_id = "lidar_link";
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
  auto cloud = input;
  const auto * original_buffer = cloud.data.data();
  PointCloudFilter(PointCloudFilterOptions{}).apply_in_place(cloud);
  EXPECT_EQ(cloud, input);
  EXPECT_EQ(cloud.data.data(), original_buffer);
}

TEST(PointCloudFilter, KeepsOrExcludesInclusiveBoxAndDropsNan)
{
  const auto input = make_cloud();
  PointCloudFilterOptions options;
  options.box_enabled = true;
  options.box_min = {0.0, 0.0, 0.0};
  options.box_max = {0.25, 0.0, 0.0};
  auto cloud = input;
  PointCloudFilter(options).apply_in_place(cloud);
  expect_records(cloud, input, {0, 1, 3});
  options.keep_inside = false;
  cloud = input;
  PointCloudFilter(options).apply_in_place(cloud);
  expect_records(cloud, input, {2, 4});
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
  auto cloud = input;
  PointCloudFilter(options).apply_in_place(cloud);
  expect_records(cloud, input, {0, 2});
}

TEST(PointCloudFilter, RunsBoxBeforeVoxelAndPreservesCompleteRecords)
{
  const auto input = make_cloud();
  PointCloudFilterOptions options;
  options.box_enabled = true;
  options.box_min[0] = 0.15;
  options.voxel_enabled = true;
  options.leaf_size_m = 1.0;
  auto cloud = input;
  PointCloudFilter(options).apply_in_place(cloud);
  expect_records(cloud, input, {1});
}

TEST(PointCloudFilter, PacksOverlappingRecordsAcrossPaddedRowsInPlace)
{
  const auto input = make_cloud();
  auto cloud = input;
  const auto * original_buffer = cloud.data.data();
  PointCloudFilterOptions options;
  options.box_enabled = true;
  options.box_max[0] = 3.0;
  PointCloudFilter(options).apply_in_place(cloud);
  expect_records(cloud, input, {0, 1, 2, 3, 4});
  EXPECT_EQ(cloud.data.data(), original_buffer);
}

TEST(PointCloudFilter, ReusesStorageAcrossGrowthDuplicatesAndFrameBoundaries)
{
  auto input = make_cloud();
  input.height = 1;
  input.width = 10000;
  input.row_step = input.width * kPointStep;
  input.data.resize(input.row_step);
  for (std::uint32_t i = 0; i < input.width; ++i) {
    const float xyz[3] = {static_cast<float>(i % 5000) - 2500.0F, 1.0F, 2.0F};
    auto * p = input.data.data() + i * kPointStep;
    std::memcpy(p, xyz, sizeof(xyz));
    std::memcpy(p + 12, &i, sizeof(i));
  }
  PointCloudFilterOptions options;
  options.voxel_enabled = true;
  options.leaf_size_m = 1.0;
  PointCloudFilter filter(options);
  for (int frame = 0; frame < 4; ++frame) {
    auto cloud = input;
    filter.apply_in_place(cloud);
    ASSERT_EQ(cloud.width, 5000u);
    ASSERT_EQ(cloud.data.size(), 5000u * kPointStep);
    EXPECT_EQ(std::memcmp(input.data.data(), cloud.data.data(), cloud.data.size()), 0);
    auto small = make_cloud();
    filter.apply_in_place(small);
    expect_records(small, make_cloud(), {0, 2, 4});
  }
}

TEST(PointCloudFilter, NonNativeLayoutKeepsCompleteRecords)
{
  auto input = make_cloud();
  input.is_bigendian = !input.is_bigendian;
  for (auto row = 0u; row < input.height; ++row) {
    for (auto col = 0u; col < input.width; ++col) {
      auto * record = input.data.data() + row * input.row_step + col * input.point_step;
      for (auto offset : {0, 4, 8}) {
        std::reverse(record + offset, record + offset + sizeof(float));
      }
    }
  }
  PointCloudFilterOptions options;
  options.voxel_enabled = true;
  options.leaf_size_m = 1.0;
  auto cloud = input;
  PointCloudFilter(options).apply_in_place(cloud);
  expect_records(cloud, input, {0, 2, 4});
}

TEST(PointCloudFilter, DisabledDoesNotParseMalformedCloud)
{
  auto cloud = make_cloud();
  cloud.fields.clear();
  --cloud.row_step;
  const auto input = cloud;
  PointCloudFilter(PointCloudFilterOptions{}).apply_in_place(cloud);
  EXPECT_EQ(cloud, input);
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
  EXPECT_THROW(PointCloudFilter(options).apply_in_place(input), std::invalid_argument);
}

}  // namespace
}  // namespace date_adapter
