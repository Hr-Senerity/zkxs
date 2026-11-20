#include "date_adapter/cloud_deskew.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <utility>

#include <geometry_msgs/msg/transform.hpp>
#include <rcl_interfaces/msg/parameter_descriptor.hpp>

namespace date_adapter
{
namespace
{

using SteadyClock = std::chrono::steady_clock;

double seconds(const builtin_interfaces::msg::Time & stamp)
{
  return stamp.sec + stamp.nanosec * 1e-9;
}

bool valid_point_time(double time)
{
  return time > 0.0 && time < 2147483648.0;  // ROS Time messages use signed 32-bit seconds.
}

rclcpp::Time ros_time(double seconds, rcl_clock_type_t clock_type)
{
  return rclcpp::Time(static_cast<std::int64_t>(seconds * 1e9), clock_type);
}

Quat rotation(const geometry_msgs::msg::Quaternion & value)
{
  return Quat(value.w, value.x, value.y, value.z).normalized();
}

Pose pose_from_transform(double time, const geometry_msgs::msg::Transform & transform)
{
  return {time, Vec(transform.translation.x, transform.translation.y, transform.translation.z),
    rotation(transform.rotation)};
}

void validate_disjoint_xyz(
  const PointCloud2 & cloud, const std::array<const PointField *, 3> & xyz)
{
  for (const auto * axis : xyz) {
    const auto axis_end = std::uint64_t{axis->offset} + field_size(axis->datatype);
    for (const auto & field : cloud.fields) {
      if (&field == axis || field.count == 0) {
        continue;
      }
      const auto bytes = std::max(std::size_t{1}, field_size(field.datatype));
      const auto field_end = std::uint64_t{field.offset} + std::uint64_t{bytes} * field.count;
      if (field.offset < axis_end && axis->offset < field_end) {
        throw std::invalid_argument("Deskew requires non-overlapping XYZ fields");
      }
    }
  }
}

}  // namespace

CloudDeskew::CloudDeskew(rclcpp::Node & node, std::function<bool(PointCloud2::UniquePtr)> publish)
: node_(node), publish_(std::move(publish)), buffer_(node.get_clock()), listener_(buffer_, &node, true)
{
  rcl_interfaces::msg::ParameterDescriptor startup_only;
  startup_only.read_only = true;
  map_ = node.declare_parameter<std::string>("deskew.frames.map", "map", startup_only);
  base_ = node.declare_parameter<std::string>("deskew.frames.base", "base_link", startup_only);
  sensor_ = node.declare_parameter<std::string>("deskew.frames.lidar", "rslidar", startup_only);
  source_ = node.declare_parameter<std::string>("deskew.motion.source", "imu", startup_only);
  if (source_ != "imu" && source_ != "tf") {
    throw std::invalid_argument("deskew.motion.source must be imu or tf");
  }
  if (map_.empty() || base_.empty() || sensor_.empty()) {
    throw std::invalid_argument("Deskew frames must be non-empty");
  }

  max_scan_duration_ = node.declare_parameter(
    "deskew.timestamp_checks.max_scan_duration_sec", 0.2, startup_only);
  max_cloud_age_ = node.declare_parameter(
    "deskew.timestamp_checks.max_cloud_age_sec", 0.5, startup_only);
  drop_non_increasing_ = node.declare_parameter(
    "deskew.timestamp_checks.drop_non_increasing", true, startup_only);
  tf_wait_timeout_ = node.declare_parameter("deskew.motion.tf_wait_timeout_sec", 0.3, startup_only);
  imu_wait_timeout_ = node.declare_parameter("deskew.motion.imu_wait_timeout_sec", 0.5, startup_only);
  if (!std::isfinite(max_scan_duration_) || max_scan_duration_ <= 0.0 ||
    !std::isfinite(max_cloud_age_) || max_cloud_age_ < 0.0 ||
    !std::isfinite(tf_wait_timeout_) || tf_wait_timeout_ <= 0.0 ||
    !std::isfinite(imu_wait_timeout_) || imu_wait_timeout_ <= 0.0)
  {
    throw std::invalid_argument("Deskew time limits must be positive and finite, except cloud age may be zero");
  }

  const auto imu = node.declare_parameter<std::string>(
    "deskew.topics.input_imu", "/rslidar_imu_data_corrected", startup_only);
  const auto odometry = node.declare_parameter<std::string>(
    "deskew.topics.input_odometry", "/lidar_odometry/pose", startup_only);
  const auto status = node.declare_parameter<std::string>(
    "deskew.topics.output_status", "/navigation/deskew_status", startup_only);
  if (source_ == "imu") {
    imu_ = node.create_subscription<sensor_msgs::msg::Imu>(
      imu, rclcpp::SensorDataQoS().keep_last(100),
      [this](sensor_msgs::msg::Imu::ConstSharedPtr message) {on_imu(*message);});
    odometry_ = node.create_subscription<nav_msgs::msg::Odometry>(
      odometry, rclcpp::SensorDataQoS(),
      [this](nav_msgs::msg::Odometry::ConstSharedPtr message) {on_pose(*message);});
  }
  status_ = node.create_publisher<std_msgs::msg::String>(status, 10);
  process_timer_ = node.create_wall_timer(std::chrono::milliseconds(5), [this] {process();});
  report_timer_ = node.create_wall_timer(std::chrono::seconds(2), [this] {report_status();});
}

void CloudDeskew::enqueue(PointCloud2::UniquePtr cloud)
{
  ++received_;
  const auto received = SteadyClock::now();
  try {
    if (cloud->header.frame_id != sensor_) {
      throw std::invalid_argument("Point cloud frame does not match deskew.frames.lidar");
    }
    validate_cloud_layout(*cloud);
    const std::array<const PointField *, 3> xyz{
      &find_float_field(*cloud, "x"), &find_float_field(*cloud, "y"), &find_float_field(*cloud, "z")};
    const auto & timestamp = find_float_field(*cloud, "timestamp");
    validate_disjoint_xyz(*cloud, xyz);
    const bool swap = needs_byte_swap(*cloud);
    double first = std::numeric_limits<double>::infinity();
    double last = 0.0;
    for (std::size_t row = 0; row < cloud->height && cloud->width != 0; ++row) {
      for (std::size_t col = 0; col < cloud->width; ++col) {
        const auto * record = cloud->data.data() + row * cloud->row_step + col * cloud->point_step;
        const double time = read_field(record, timestamp, swap);
        if (valid_point_time(time)) {
          first = std::min(first, time);
          last = std::max(last, time);
        }
      }
    }
    if (first > last || last - first > max_scan_duration_) {
      throw std::invalid_argument("Invalid point timestamp range for deskew");
    }

    if (pending_.size() == kQueueLimit) {
      pending_.pop_front();
      ++overflow_drop_;
    }
    pending_.push_back({std::move(cloud), xyz, &timestamp, swap, first, last, received});
    ++queued_;
  } catch (const std::invalid_argument & error) {
    ++processed_;
    ++dropped_;
    RCLCPP_WARN_THROTTLE(node_.get_logger(), *node_.get_clock(), 5000, "%s", error.what());
  }
}

bool CloudDeskew::load_extrinsic()
{
  if (extrinsic_ready_) {
    return true;
  }
  try {
    const auto tf = buffer_.lookupTransform(base_, sensor_, tf2::TimePointZero);
    const auto pose = pose_from_transform(0.0, tf.transform);
    sensor_p_ = pose.p;
    sensor_q_ = pose.q;
    extrinsic_ready_ = true;
  } catch (const tf2::TransformException &) {
    return false;
  }
  return true;
}

void CloudDeskew::on_imu(const sensor_msgs::msg::Imu & message)
{
  if (message.header.frame_id != sensor_ || !load_extrinsic()) {
    return;
  }
  const double time = seconds(message.header.stamp);
  const auto & angular = message.angular_velocity;
  const Vec w = sensor_q_ * Vec(angular.x, angular.y, angular.z);
  if (!w.allFinite() || (!gyros_.empty() && time <= gyros_.back().t)) {
    return;
  }

  Quat q = Quat::Identity();
  if (!gyros_.empty()) {
    const auto & previous = gyros_.back();
    const double dt = time - previous.t;
    if (dt > 0.1) {
      gyros_.clear();
    } else {
      q = integrate_rotation(previous.q, previous.w, w, dt);
    }
  }
  gyros_.push_back({time, w, q});
  if (gyros_.size() > 800) {
    gyros_.pop_front();
  }
}

void CloudDeskew::on_pose(const nav_msgs::msg::Odometry & message)
{
  if (message.header.frame_id != map_ || message.child_frame_id != base_) {
    return;
  }
  const double time = seconds(message.header.stamp);
  if (!poses_.empty() && time <= poses_.back().t) {
    return;
  }
  const auto & pose = message.pose.pose;
  poses_.push_back({time, Vec(pose.position.x, pose.position.y, pose.position.z),
    rotation(pose.orientation)});
  if (poses_.size() > 30) {
    poses_.pop_front();
  }
}

template<typename PoseAt>
void CloudDeskew::rewrite(Frame & frame, double reference, const PoseAt & pose_at)
{
  auto & cloud = *frame.cloud;
  const Pose reference_pose = pose_at(reference);
  PackedRecords packed(cloud);
  for (std::size_t row = 0; row < cloud.height; ++row) {
    for (std::size_t col = 0; col < cloud.width; ++col) {
      auto * record = cloud.data.data() + row * cloud.row_step + col * cloud.point_step;
      const double time = read_field(record, *frame.timestamp, frame.swap);
      if (!valid_point_time(time) || time < frame.first || time > frame.last) {
        continue;
      }
      Vec point;
      for (std::size_t axis = 0; axis < frame.xyz.size(); ++axis) {
        point[axis] = read_field(record, *frame.xyz[axis], frame.swap);
      }
      if (!point.allFinite()) {
        continue;
      }
      const Vec corrected = point_in_reference(point, pose_at(time), reference_pose);
      bool representable = corrected.allFinite();
      for (std::size_t axis = 0; axis < frame.xyz.size(); ++axis) {
        if (frame.xyz[axis]->datatype == PointField::FLOAT32 &&
          std::abs(corrected[axis]) > std::numeric_limits<float>::max())
        {
          representable = false;
        }
      }
      if (!representable) {
        continue;
      }
      for (std::size_t axis = 0; axis < frame.xyz.size(); ++axis) {
        write_field(record, *frame.xyz[axis], corrected[axis], frame.swap);
      }
      packed.retain(record);
    }
  }
  packed.finish();
  cloud.header.stamp = ros_time(reference, node_.get_clock()->get_clock_type());
}

bool CloudDeskew::apply_imu(Frame & frame, double reference)
{
  if (!load_extrinsic()) {
    waiting_ = "extrinsic";
    return false;
  }
  if (gyros_.size() < 2 || poses_.size() < 2) {
    waiting_ = "inputs";
    return false;
  }
  const auto after = std::upper_bound(
    poses_.begin(), poses_.end(), frame.last, [](double time, const Pose & pose) {
      return time < pose.t;
    });
  if (after == poses_.begin() || std::prev(after) == poses_.begin()) {
    waiting_ = "anchor";
    return false;
  }
  const auto & anchor = *std::prev(after);
  const auto & previous = *std::prev(after, 2);
  const double start = std::min(frame.first, anchor.t);
  if (frame.last - anchor.t > 0.25 || gyros_.front().t > start || gyros_.back().t < frame.last) {
    waiting_ = "coverage";
    return false;
  }
  for (auto current = std::next(gyros_.begin()); current != gyros_.end(); ++current) {
    const auto & before = *std::prev(current);
    if (current->t >= start && before.t <= frame.last && current->t - before.t > 0.03) {
      waiting_ = "gyro_gap";
      return false;
    }
  }
  const Vec velocity = (anchor.p - previous.p) / (anchor.t - previous.t);
  const Quat anchor_rotation = anchor.q * gyro_at(gyros_, anchor.t).conjugate();
  anchor_age_ms_ = (frame.last - anchor.t) * 1000.0;
  rewrite(frame, reference, [&](double time) {
    const Quat base_q = anchor_rotation * gyro_at(gyros_, time);
    return Pose{time, anchor.p + velocity * (time - anchor.t) + base_q * sensor_p_,
      base_q * sensor_q_};
  });
  return true;
}

bool CloudDeskew::apply_tf(Frame & frame, double reference)
{
  const auto clock = node_.get_clock()->get_clock_type();
  Pose first, last;
  try {
    first = pose_from_transform(frame.first, buffer_.lookupTransform(
        map_, sensor_, ros_time(frame.first, clock)).transform);
    last = pose_from_transform(frame.last, buffer_.lookupTransform(
        map_, sensor_, ros_time(frame.last, clock)).transform);
  } catch (const tf2::TransformException & error) {
    waiting_ = "tf";
    RCLCPP_DEBUG(node_.get_logger(), "Waiting for deskew TF: %s", error.what());
    return false;
  }
  rewrite(frame, reference, [&](double time) {return interpolate_pose(first, last, time);});
  return true;
}

void CloudDeskew::process()
{
  if (pending_.empty()) {
    return;
  }
  auto & frame = pending_.front();
  const double now = node_.get_clock()->now().seconds();
  if ((max_cloud_age_ > 0.0 && now - frame.first > max_cloud_age_) ||
    (drop_non_increasing_ && frame.last <= last_stamp_))
  {
    pending_.pop_front();
    ++processed_;
    ++dropped_;
    waiting_.clear();
    return;
  }

  const auto begin = SteadyClock::now();
  const double reference = frame.first + 0.5 * (frame.last - frame.first);
  try {
    const bool use_imu = source_ == "imu";
    if (!(use_imu ? apply_imu(frame, reference) : apply_tf(frame, reference))) {
      const double waited = std::chrono::duration<double>(begin - frame.received).count();
      if (use_imu ? waited > imu_wait_timeout_ :
        (waited > tf_wait_timeout_ || now - reference > tf_wait_timeout_))
      {
        ++(use_imu ? imu_timeout_drop_ : tf_timeout_drop_);
        pending_.pop_front();
        ++processed_;
        waiting_ = use_imu ? "imu_timeout" : "tf_timeout";
      }
      return;
    }

    if (publish_(std::move(frame.cloud))) {
      ++published_;
      last_stamp_ = frame.last;
      processing_ms_ = std::chrono::duration<double, std::milli>(SteadyClock::now() - begin).count();
      age_ms_ = (node_.get_clock()->now().seconds() - reference) * 1000.0;
    } else {
      ++dropped_;
    }
  } catch (const std::exception & error) {
    ++dropped_;
    RCLCPP_WARN_THROTTLE(node_.get_logger(), *node_.get_clock(), 5000, "%s", error.what());
  }
  pending_.pop_front();
  ++processed_;
  waiting_.clear();
}

void CloudDeskew::report_status()
{
  std_msgs::msg::String status;
  std::ostringstream out;
  out << "{\"received\":" << received_ << ",\"queued\":" << queued_
      << ",\"processed\":" << processed_ << ",\"published\":" << published_
      << ",\"dropped\":" << dropped_ << ",\"tf_wait_timeout_drop\":" << tf_timeout_drop_
      << ",\"imu_wait_timeout_drop\":" << imu_timeout_drop_
      << ",\"queue_overflow_drop\":" << overflow_drop_ << ",\"pending\":" << pending_.size()
      << ",\"processing_ms\":" << processing_ms_ << ",\"age_ms\":" << age_ms_
      << ",\"anchor_age_ms\":" << anchor_age_ms_ << ",\"waiting\":\"" << waiting_ << "\"}";
  status.data = out.str();
  status_->publish(status);
}

}  // namespace date_adapter
