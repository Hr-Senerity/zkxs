#pragma once

#include <array>
#include <chrono>
#include <deque>
#include <functional>
#include <string>

#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include "date_adapter/nav_motion.hpp"
#include "date_adapter/pointcloud_records.hpp"

namespace date_adapter
{

class CloudDeskew
{
public:
  CloudDeskew(rclcpp::Node & node, std::function<bool(PointCloud2::UniquePtr)> publish);
  void enqueue(PointCloud2::UniquePtr cloud);

private:
  struct Frame
  {
    PointCloud2::UniquePtr cloud;
    std::array<const PointField *, 3> xyz;
    const PointField * timestamp;
    bool swap;
    double first;
    double last;
    std::chrono::steady_clock::time_point received;
  };

  bool load_extrinsic();
  void on_imu(const sensor_msgs::msg::Imu & message);
  void on_pose(const nav_msgs::msg::Odometry & message);
  void process();
  bool apply_imu(Frame & frame, double reference);
  bool apply_tf(Frame & frame, double reference);

  template<typename PoseAt>
  void rewrite(Frame & frame, double reference, const PoseAt & pose_at);

  void report_status();

  static constexpr std::size_t kQueueLimit = 3;

  rclcpp::Node & node_;
  std::function<bool(PointCloud2::UniquePtr)> publish_;
  tf2_ros::Buffer buffer_;
  tf2_ros::TransformListener listener_;
  std::string map_, base_, sensor_, source_, waiting_;
  bool extrinsic_ready_ = false;
  Vec sensor_p_;
  Quat sensor_q_;
  double max_scan_duration_, max_cloud_age_, tf_wait_timeout_, imu_wait_timeout_;
  bool drop_non_increasing_;
  std::deque<Gyro> gyros_;
  std::deque<Pose> poses_;
  std::deque<Frame> pending_;
  double last_stamp_ = 0.0;
  double processing_ms_ = 0.0, age_ms_ = 0.0, anchor_age_ms_ = 0.0;
  std::size_t received_ = 0, queued_ = 0, processed_ = 0, published_ = 0, dropped_ = 0;
  std::size_t tf_timeout_drop_ = 0, imu_timeout_drop_ = 0, overflow_drop_ = 0;

  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odometry_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_;
  rclcpp::TimerBase::SharedPtr process_timer_, report_timer_;
};

}  // namespace date_adapter
