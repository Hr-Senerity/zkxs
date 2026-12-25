#include "aether_dwb_hot/track_body.hpp"
#include "aether_dwb_hot/retreat_limits.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <memory>
#include <mutex>
#include <numbers>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <nav2_behaviors/timed_behavior.hpp>
#include <nav2_msgs/action/back_up.hpp>
#include <nav2_util/node_utils.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <tf2/LinearMath/Transform.hpp>

namespace aether_dwb_hot
{
namespace
{
using Action = nav2_msgs::action::BackUp;
using Base = nav2_behaviors::TimedBehavior<Action>;
using nav2_behaviors::ResultStatus;
using nav2_behaviors::Status;
using SteadyClock = std::chrono::steady_clock;
using Grid = nav_msgs::msg::OccupancyGrid;
using Cloud = sensor_msgs::msg::PointCloud2;
using Odometry = nav_msgs::msg::Odometry;
using Pose = geometry_msgs::msg::Pose2D;

constexpr double max_distance = 0.18;
constexpr double rear_buffer = 0.04;
constexpr double observation_cell = 0.05;
constexpr double min_height = 0.05;
constexpr double max_height = 0.50;
constexpr double split_height = 0.22;
constexpr double scan_age = 0.25;
constexpr auto scan_discovery_timeout = std::chrono::seconds(1);
constexpr double odom_age = 0.20;
constexpr auto standstill_time = std::chrono::milliseconds(120);

template<typename Message>
struct Observation
{
  typename Message::ConstSharedPtr data;
  SteadyClock::time_point received{};
};

struct Inputs
{
  Observation<Grid> grid;
  Observation<Cloud> scan;
  Observation<Odometry> odom;
};

std::optional<Pose> planarPose(
  double x, double y, const geometry_msgs::msg::Quaternion & orientation)
{
  const double norm = std::hypot(std::hypot(orientation.x, orientation.y),
      std::hypot(orientation.z, orientation.w));
  if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(norm) ||
    std::abs(norm - 1.0) > 0.01)
  {
    return std::nullopt;
  }
  Pose pose;
  pose.x = x;
  pose.y = y;
  pose.theta = tf2::getYaw(orientation);
  return pose;
}

std::pair<double, double> bodyCoordinates(const Pose & pose, double x, double y)
{
  const double dx = x - pose.x, dy = y - pose.y;
  const double c = std::cos(pose.theta), s = std::sin(pose.theta);
  return {c * dx + s * dy, -s * dx + c * dy};
}

bool sweptFootprintFree(const body::Envelope & shape, const Grid & grid, const Pose & pose, double reach)
{
  const auto & info = grid.info;
  const auto & origin = info.origin;
  if (!std::isfinite(info.resolution) || info.resolution <= 0.0 ||
    info.resolution > observation_cell + 1e-7 || !info.width || !info.height ||
    grid.data.size() != static_cast<std::size_t>(info.width) * info.height ||
    !std::isfinite(origin.position.x) || !std::isfinite(origin.position.y) ||
    origin.orientation.x != 0.0 || origin.orientation.y != 0.0 ||
    origin.orientation.z != 0.0 || std::abs(origin.orientation.w) != 1.0)
  {
    return false;
  }

  const double x = (pose.x - origin.position.x) / info.resolution;
  const double y = (pose.y - origin.position.y) / info.resolution;
  const double radius = std::ceil(std::hypot(shape.rear + reach, std::max(shape.left, shape.right)) / info.resolution) + 1.0;
  if (x - radius < 0.0 || y - radius < 0.0 || x + radius >= info.width || y + radius >= info.height) {
    return false;
  }
  const double margin =
    info.resolution * (std::abs(std::cos(pose.theta)) + std::abs(std::sin(pose.theta))) / 2.0;
  for (int row = static_cast<int>(y - radius); row <= y + radius; ++row) {
    for (int column = static_cast<int>(x - radius); column <= x + radius; ++column) {
      const auto [px, py] = bodyCoordinates(pose, origin.position.x + (column + 0.5) * info.resolution,
          origin.position.y + (row + 0.5) * info.resolution);
      if (px < -shape.rear - reach - margin || px > shape.front + margin ||
        py < -shape.right - margin || py > shape.left + margin)
      {
        continue;
      }
      const auto value = grid.data[static_cast<std::size_t>(row) * info.width + column];
      // This loop checks the whole padded footprint, so count each occupied cell once.
      if (value < 0 || value >= 100) {
        return false;
      }
    }
  }
  return true;
}

std::optional<std::size_t> floatField(const Cloud & scan, const std::string & name)
{
  for (const auto & field : scan.fields) {
    if (field.name == name && field.datatype == sensor_msgs::msg::PointField::FLOAT32 &&
      field.count == 1 && field.offset <= scan.point_step - sizeof(float))
    {
      return field.offset;
    }
  }
  return std::nullopt;
}

double coordinate(const std::uint8_t * point, std::size_t offset)
{
  float value{};
  std::memcpy(&value, point + offset, sizeof(value));
  return value;
}

bool rearObservedFree(const body::Envelope & shape, const Cloud & scan, const tf2::Transform & sensor_to_body,
  const tf2::Transform & mount, double reach)
{
  if (!scan.width || !scan.height || scan.is_bigendian || scan.point_step < 3 * sizeof(float) ||
    scan.row_step != static_cast<std::size_t>(scan.width) * scan.point_step ||
    scan.data.size() != static_cast<std::size_t>(scan.row_step) * scan.height)
  {
    return false;
  }
  const auto x_field = floatField(scan, "x");
  const auto y_field = floatField(scan, "y");
  const auto z_field = floatField(scan, "z");
  if (!x_field || !y_field || !z_field) {
    return false;
  }

  const auto origin = sensor_to_body.getOrigin();
  // The raw scan spans approximately 100 ms. Keep rear_buffer beyond the full braking reach.
  const auto columns = static_cast<std::size_t>(std::ceil(reach / observation_cell));
  const auto rows = static_cast<std::size_t>(std::ceil((shape.left + shape.right) / observation_cell));
  const double dx = reach / columns, dy = (shape.left + shape.right) / rows;
  std::vector<std::uint8_t> seen(columns * rows, 0);
  for (std::size_t i = 0; i < scan.data.size(); i += scan.point_step) {
    const auto * sample = scan.data.data() + i;
    const tf2::Vector3 raw(coordinate(sample, *x_field), coordinate(sample, *y_field),
      coordinate(sample, *z_field));
    const double range_squared = raw.length2();
    if (!body::usableReturn(range_squared)) {
      continue;
    }
    const auto sampled = mount * raw;
    if (sampled.z() >= min_height && sampled.z() <= max_height &&
      shape.intrudes(sampled.x(), sampled.y())) {return false;}
    const auto point = sensor_to_body * raw;
    // Check every side in the raw scan, including returns inside the old self mask.
    if (shape.intrudes(point.x(), point.y(), reach) &&
      point.z() >= min_height && point.z() <= max_height)
    {
      return false;
    }
    if (range_squared < .04 || point.x() >= origin.x() || point.x() > -shape.rear + .015) {
      continue;
    }
    const double range = std::sqrt(range_squared);
    for (std::size_t column = 0; column < columns; ++column) {
      const double x = -shape.rear - (column + 0.5) * dx;
      const double t = (x - origin.x()) / (point.x() - origin.x());
      if (t <= 0.0 || t >= 1.0 || (1.0 - t) * range < 0.04) {
        continue;
      }
      const double y = origin.y() + t * (point.y() - origin.y());
      const double z = origin.z() + t * (point.z() - origin.z());
      if (y < -shape.right || y >= shape.left || z < min_height || z > max_height) {
        continue;
      }
      const auto row = static_cast<std::size_t>((y + shape.right) / dy);
      if (row < rows) {
        seen[column * rows + row] |= z < split_height ? 1 : 2;
      }
    }
  }
  // A missing, occluded or vertically unobserved cell is not free space.
  return std::all_of(seen.begin(), seen.end(), [](auto cell) {return cell == 3;});
}
}  // namespace

class GuardedBackUp : public Base
{
public:
  nav2_core::CostmapInfoType getResourceInfo() override {return nav2_core::CostmapInfoType::LOCAL;}

  ResultStatus onRun(const std::shared_ptr<const Action::Goal> goal) override
  {
    distance_ = std::abs(goal->target.x);
    speed_ = std::abs(goal->speed);
    const auto allowance = rclcpp::Duration(goal->time_allowance);
    if (!std::isfinite(distance_) || distance_ <= 0.0 || distance_ > max_distance + 1e-6 ||
      !std::isfinite(speed_) || speed_ <= 0.0 || speed_ > retreat::straight_ceiling + 1e-6 ||
      goal->target.y != 0.0 || goal->target.z != 0.0 ||
      allowance.seconds() <= 0.0 || allowance.seconds() > 6.0)
    {
      stopRobot();
      return {Status::FAILED, Action::Result::INVALID_INPUT};
    }

    distance_ = std::min(distance_, max_distance);
    speed_ = std::min(speed_, retreat::straight_ceiling);
    const auto node = node_.lock();
    if (!node) {
      return blocked("behavior server unavailable");
    }
    {
      const std::lock_guard lock(mutex_);
      inputs_.scan = {};
      const auto generation = ++scan_generation_;
      scan_sub_ = node->create_subscription<Cloud>(scan_topic_, rclcpp::SensorDataQoS().keep_last(1),
        [this, generation](Cloud::ConstSharedPtr scan) {
          const std::lock_guard lock(mutex_);
          if (generation == scan_generation_) {
            inputs_.scan = {std::move(scan), SteadyClock::now()};
          }
        });
    }
    const auto now = SteadyClock::now();
    deadline_ = now + std::chrono::nanoseconds(allowance.nanoseconds());
    scan_discovery_deadline_ = now + scan_discovery_timeout;
    start_.reset();
    braking_ = false;
    beginStop(now);
    return {Status::SUCCEEDED, Action::Result::NONE};
  }

  ResultStatus onCycleUpdate() override
  {
    const auto now = SteadyClock::now();
    if (now >= deadline_) {
      stopRobot();
      return {Status::FAILED, Action::Result::TIMEOUT};
    }
    const auto inputs = snapshot();

    if (!start_ || braking_) {
      stopRobot();
      if (!confirmedStopped(inputs.odom)) {
        return {Status::RUNNING};
      }
      if (braking_) {
        return {Status::SUCCEEDED, Action::Result::NONE};
      }
      if (!inputs.scan.data && now < scan_discovery_deadline_) {
        return {Status::RUNNING};
      }
    }

    try {
      const auto map_tf = tf_->lookupTransform(local_frame_, robot_base_frame_, tf2::TimePointZero);
      const auto map_pose = planarPose(map_tf.transform.translation.x, map_tf.transform.translation.y,
          map_tf.transform.rotation);
      if (!map_pose || !freshStamp(map_tf.header.stamp, 0.25) || !fresh(inputs.odom, odom_age) ||
        inputs.odom.data->child_frame_id != robot_base_frame_ ||
        inputs.odom.data->header.frame_id.empty())
      {
        return blocked("pose or odometry stale");
      }
      const auto & odom = *inputs.odom.data;
      const auto & wheel = odom.pose.pose;
      const auto wheel_pose = planarPose(wheel.position.x, wheel.position.y, wheel.orientation);
      if (!wheel_pose) {
        return blocked("invalid odometry pose");
      }
      if (!start_) {
        start_ = Start{*map_pose, *wheel_pose, odom.header.frame_id};
      }

      const auto [along, lateral] = bodyCoordinates(start_->map, map_pose->x, map_pose->y);
      const auto [wheel_along, wheel_lateral] = bodyCoordinates(start_->wheel,
          wheel_pose->x, wheel_pose->y);
      constexpr double turn = 2.0 * std::numbers::pi;
      const auto & velocity = odom.twist.twist;
      if (odom.header.frame_id != start_->wheel_frame ||
        std::abs(along - wheel_along) > 0.04 ||
        std::max(std::abs(lateral), std::abs(wheel_lateral)) > 0.03 ||
        std::max(along, wheel_along) > 0.02 ||
        std::min(along, wheel_along) < -distance_ - 0.02 ||
        std::abs(std::remainder(map_pose->theta - start_->map.theta, turn)) > 0.12 ||
        std::abs(std::remainder(wheel_pose->theta - start_->wheel.theta, turn)) > 0.12 ||
        !std::isfinite(velocity.linear.x) || !std::isfinite(velocity.linear.y) ||
        !std::isfinite(velocity.angular.z) || std::abs(velocity.linear.y) > 0.015 ||
        std::abs(velocity.angular.z) > 0.12 || velocity.linear.x > 0.02 ||
        velocity.linear.x < -std::min(speed_, retreat::speedLimit(distance_)) - 0.025)
      {
        return blocked("motion outside the straight retreat");
      }

      const auto traveled = std::max(0.0, -std::min(along, wheel_along));
      auto feedback = std::make_shared<Action::Feedback>();
      feedback->distance_traveled = traveled;
      action_server_->publish_feedback(feedback);

      if (traveled >= distance_ - 0.006) {
        braking_ = true;
        beginStop(now);
        return {Status::RUNNING};
      }

      const double remaining = std::clamp(distance_ + std::max(along, wheel_along), 0.0, max_distance);
      // Use the greater traveled distance for braking, but check the longer
      // remaining path and both measured and commanded stopping distances.
      const double measured = std::max(0.0, -velocity.linear.x);
      const double speed = std::min(speed_, retreat::commandLimit(
          distance_ - traveled, measured, 1.0 / cycle_frequency_));
      if (speed <= 0.0) {
        return blocked("invalid reverse speed budget");
      }
      const double reach = std::max(remaining,
          retreat::stopDistance(std::max(measured, speed))) + rear_buffer;
      if (!fresh(inputs.grid, 0.75) || inputs.grid.data->header.frame_id != local_frame_ ||
        !sweptFootprintFree(shape_, *inputs.grid.data, *map_pose, reach))
      {
        return blocked("swept footprint is occupied or unknown");
      }
      if (!fresh(inputs.scan, scan_age) || inputs.scan.data->header.frame_id != lidar_frame_) {
        return blocked("raw Airy observation stale");
      }
      const auto lidar = tf_->lookupTransform(odom.header.frame_id, lidar_frame_,
          rclcpp::Time(inputs.scan.data->header.stamp)).transform;
      const auto mount_tf = tf_->lookupTransform(robot_base_frame_, lidar_frame_,
          rclcpp::Time(inputs.scan.data->header.stamp)).transform;
      if (!finiteTransform(lidar) || !finiteTransform(mount_tf)) {
        return blocked("invalid lidar transform");
      }

      const auto & a = mount_tf.rotation;
      const auto & b = mount_tf.translation;
      const tf2::Transform mount(tf2::Quaternion(a.x, a.y, a.z, a.w),
          tf2::Vector3(b.x, b.y, b.z));
      const auto & q = lidar.rotation;
      const auto & t = lidar.translation;
      const tf2::Transform lidar_to_odom(tf2::Quaternion(q.x, q.y, q.z, q.w),
          tf2::Vector3(t.x, t.y, t.z));
      tf2::Quaternion rotation;
      rotation.setRPY(0.0, 0.0, wheel_pose->theta);
      const tf2::Transform body_to_odom(rotation,
          tf2::Vector3(wheel_pose->x, wheel_pose->y, 0.0));
      if (!rearObservedFree(shape_, *inputs.scan.data, body_to_odom.inverseTimes(lidar_to_odom), mount, reach) ||
        !fresh(inputs.scan, scan_age) || !fresh(inputs.odom, odom_age))
      {
        return blocked("rear LiDAR coverage incomplete or obstructed");
      }

      auto command = std::make_unique<geometry_msgs::msg::TwistStamped>();
      command->header.stamp = clock_->now();
      command->header.frame_id = robot_base_frame_;
      command->twist.linear.x = -speed;
      vel_pub_->publish(std::move(command));
      return {Status::RUNNING};
    } catch (const tf2::TransformException &) {
      return blocked("scan-time or current-pose TF unavailable");
    }
  }

  void onConfigure() override
  {
    const auto node = node_.lock();
    if (!node) {
      throw std::runtime_error("Unable to configure guarded backup");
    }
    shape_ = body::configured(*node);
    const auto prefix = behavior_name_ + ".";
    const auto parameter = [&](const std::string & key, const std::string & fallback) {
        nav2_util::declare_parameter_if_not_declared(node, prefix + key,
          rclcpp::ParameterValue(fallback));
        return node->get_parameter(prefix + key).as_string();
      };
    map_sub_ = subscribe(node, parameter("checked_costmap_topic", "/local_costmap/costmap"),
        rclcpp::QoS(1).reliable().transient_local(), inputs_.grid);
    scan_topic_ = parameter("checked_scan_topic", "/lidar/points_raw");
    odom_sub_ = subscribe(node, parameter("checked_odom_topic", "/odom"),
        rclcpp::SensorDataQoS().keep_last(1), inputs_.odom);
    lidar_frame_ = parameter("lidar_frame", "lidar_link");
  }

  void onActionCompletion(std::shared_ptr<Action::Result>) override
  {
    closeScan();
  }

  void deactivate() override
  {
    Base::deactivate();
    closeScan();
  }

  void onCleanup() override
  {
    map_sub_.reset();
    closeScan();
    odom_sub_.reset();
    std::lock_guard lock(mutex_);
    inputs_ = {};
  }

private:
  void closeScan()
  {
    const std::lock_guard lock(mutex_);
    scan_sub_.reset();
    ++scan_generation_;
    inputs_.scan = {};
  }

  struct Start
  {
    Pose map;
    Pose wheel;
    std::string wheel_frame;
  };

  static bool finiteTransform(const geometry_msgs::msg::Transform & transform)
  {
    const auto & position = transform.translation;
    return planarPose(position.x, position.y, transform.rotation).has_value() &&
           std::isfinite(position.z);
  }

  template<typename Message>
  typename rclcpp::Subscription<Message>::SharedPtr subscribe(
    const rclcpp_lifecycle::LifecycleNode::SharedPtr & node, const std::string & topic,
    const rclcpp::QoS & qos, Observation<Message> & observation)
  {
    return node->create_subscription<Message>(topic, qos,
      [this, &observation](typename Message::ConstSharedPtr message) {
        const std::lock_guard lock(mutex_);
        observation = {std::move(message), SteadyClock::now()};
      });
  }

  Inputs snapshot()
  {
    const std::lock_guard lock(mutex_);
    return inputs_;
  }

  bool freshStamp(const builtin_interfaces::msg::Time & stamp, double limit) const
  {
    if (stamp.sec < 0 || stamp.nanosec >= 1000000000U ||
      (stamp.sec == 0 && stamp.nanosec == 0))
    {
      return false;
    }
    const auto age = (clock_->now() - rclcpp::Time(stamp, clock_->get_clock_type())).seconds();
    return age >= -0.025 && age <= limit;
  }

  template<typename Message>
  bool fresh(const Observation<Message> & observation, double limit) const
  {
    return observation.data &&
           std::chrono::duration<double>(SteadyClock::now() - observation.received).count() <= limit &&
           freshStamp(observation.data->header.stamp, limit);
  }

  void beginStop(SteadyClock::time_point now)
  {
    stopRobot();
    zero_since_ = now;
    first_still_stamp_.reset();
  }

  bool confirmedStopped(const Observation<Odometry> & observation)
  {
    if (!fresh(observation, odom_age) || observation.received <= zero_since_ ||
      observation.data->child_frame_id != robot_base_frame_)
    {
      first_still_stamp_.reset();
      return false;
    }
    const auto & velocity = observation.data->twist.twist;
    if (!(std::hypot(velocity.linear.x, velocity.linear.y) <= 0.015 &&
      std::abs(velocity.angular.z) <= 0.05))
    {
      first_still_stamp_.reset();
      return false;
    }
    const auto stamp = rclcpp::Time(observation.data->header.stamp, clock_->get_clock_type());
    if (!first_still_stamp_ || stamp < *first_still_stamp_) {
      first_still_stamp_ = stamp;
    }
    return (stamp - *first_still_stamp_).nanoseconds() >=
           std::chrono::duration_cast<std::chrono::nanoseconds>(standstill_time).count();
  }

  ResultStatus blocked(const char * reason)
  {
    stopRobot();
    RCLCPP_WARN(logger_, "BackUp blocked: %s", reason);
    return {Status::FAILED, Action::Result::COLLISION_AHEAD};
  }

  std::mutex mutex_;
  Inputs inputs_;
  std::string lidar_frame_;
  std::string scan_topic_;
  std::uint64_t scan_generation_{0};
  std::optional<Start> start_;
  SteadyClock::time_point deadline_{};
  SteadyClock::time_point scan_discovery_deadline_{};
  SteadyClock::time_point zero_since_{};
  std::optional<rclcpp::Time> first_still_stamp_;
  body::Envelope shape_;
  bool braking_{false};
  double distance_{0.0};
  double speed_{0.0};
  rclcpp::Subscription<Grid>::SharedPtr map_sub_;
  rclcpp::Subscription<Cloud>::SharedPtr scan_sub_;
  rclcpp::Subscription<Odometry>::SharedPtr odom_sub_;
};
}  // namespace aether_dwb_hot

PLUGINLIB_EXPORT_CLASS(aether_dwb_hot::GuardedBackUp, nav2_core::Behavior)
