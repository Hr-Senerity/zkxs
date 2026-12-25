#include <cstring>
#include <gtest/gtest.h>
#include "source/source_driver.hpp"
#include "source/source_pointcloud_ros.hpp"

namespace robosense {
namespace lidar {
TEST(LidarContract, XyzirtRetainsAbsoluteSeconds)
{
  LidarPointCloudMsg input;
  input.width = 2;
  input.height = 1;
  input.timestamp = 1700000000.125;
  input.points.resize(2);
  input.points[0].timestamp = input.timestamp;
  input.points[1].timestamp = input.timestamp + 0.03125;
  const auto out = toRosMsg(input, "lidar_link", false);
  ASSERT_EQ(out->point_step, 26U);
  ASSERT_EQ(out->data.size(), 52U);
  ASSERT_EQ(out->fields.size(), 6U);
  EXPECT_FALSE(out->is_bigendian);
  EXPECT_EQ(out->header.frame_id, "lidar_link");
  EXPECT_EQ(out->header.stamp.sec, 1700000000);
  EXPECT_EQ(out->header.stamp.nanosec, 125000000U);
  const char* names[] = {"x", "y", "z", "intensity", "ring", "timestamp"};
  const unsigned offsets[] = {0, 4, 8, 12, 16, 18};
  using Field = sensor_msgs::msg::PointField;
  for (size_t i = 0; i < 6; ++i)
  {
    EXPECT_EQ(out->fields[i].name, names[i]);
    EXPECT_EQ(out->fields[i].offset, offsets[i]);
    EXPECT_EQ(out->fields[i].datatype, i < 4 ? Field::FLOAT32 : i == 4 ? Field::UINT16 : Field::FLOAT64);
  }
  double point_time;
  std::memcpy(&point_time, out->data.data() + 26 + 18, sizeof(point_time));
  EXPECT_DOUBLE_EQ(point_time, input.points[1].timestamp);
}

TEST(LidarContract, AiryConvertsGAndKeepsGyroAndTime)
{
  auto packet = std::make_shared<ImuData>();
  packet->timestamp = 10.25;
  packet->linear_acceleration_z = -1.0;
  packet->angular_velocity_x = 0.25;
  auto msg = toRosMsg(packet, "lidar_link");
  msg.linear_acceleration_covariance[4] = 2.;
  convertAiryToSI(msg);
  EXPECT_EQ(msg.header.frame_id, "airy_imu");
  EXPECT_EQ(msg.header.stamp.sec, 10);
  EXPECT_EQ(msg.header.stamp.nanosec, 250000000U);
  EXPECT_DOUBLE_EQ(msg.linear_acceleration.z, -9.80665);
  EXPECT_DOUBLE_EQ(msg.angular_velocity.x, 0.25);
  EXPECT_DOUBLE_EQ(msg.linear_acceleration_covariance[4], 2. * 9.80665 * 9.80665);
}
}
}
