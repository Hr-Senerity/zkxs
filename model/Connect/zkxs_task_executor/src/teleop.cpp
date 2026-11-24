#include "zkxs_task_executor/node.hpp"
#include "zkxs_task_executor/program_manager.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>

namespace zkxs_task_executor
{
namespace
{
using namespace std::chrono_literals;
constexpr auto command_timeout = 200ms;
constexpr auto guard_timeout = 150ms;
}

void TaskExecutor::configure_teleop()
{
  if (!declare_parameter("enable_teleop", false)) {
    return;
  }
  if (declare_parameter("teleop_guard_from_costmap", true)) {
    configure_teleop_guard();
  } else {
    guard_sub_ = create_subscription<Guard>("/control/direct_motion_guard", rclcpp::QoS(1).reliable(),
      [this](Guard::ConstSharedPtr data) {
        update(guard_, *data, guard_timeout);
        if (!data->teleop_clear) {
          stop_teleop();
        }
      });
  }
  teleop_velocity_ = create_publisher<DirectCommand>("/teleop/cmd_vel", rclcpp::SensorDataQoS().keep_last(1));
  teleop_server_ = create_service<srv::Teleop>("~/teleop",
    [this](const srv::Teleop::Request::SharedPtr request, srv::Teleop::Response::SharedPtr response) {
      if (const auto error = teleop_request(*request)) {
        response->error_code = error;
      }
    });
  teleop_timer_ = create_wall_timer(20ms, [this] {
      if (guard_publisher_) {
        Guard result;
        result.stamp = now();
        result.teleop_clear = costmap_clear();
        update(guard_, result, guard_timeout);
        guard_publisher_->publish(result);
      }
      tick_teleop();
    });
}

void TaskExecutor::configure_motion_tf()
{
  if (!guard_tf_) {
    guard_tf_ = std::make_shared<tf2_ros::Buffer>(get_clock());
    guard_listener_ = std::make_unique<tf2_ros::TransformListener>(*guard_tf_, shared_from_this(), false);
  }
}

void TaskExecutor::configure_teleop_guard()
{
  using Grid = nav_msgs::msg::OccupancyGrid;
  using Scan = sensor_msgs::msg::PointCloud2;
  configure_motion_tf();
  guard_publisher_ = create_publisher<Guard>("/control/direct_motion_guard", rclcpp::QoS(1).reliable());
  guard_costmap_sub_ = create_subscription<Grid>("/local_costmap/costmap",
    rclcpp::QoS(1).reliable().transient_local(), [this](Grid::ConstSharedPtr msg) {
      if (!guard_costmap_ || stamp_ns(msg->header.stamp) > stamp_ns(guard_costmap_->header.stamp)) {
        guard_costmap_ = std::move(msg);
        guard_costmap_received_ = Clock::now();
      }
    });
  guard_scan_sub_ = create_subscription<Scan>("/lidar_odometry/deskewed_scan_points",
    rclcpp::SensorDataQoS(), [this](Scan::ConstSharedPtr msg) {
      const auto time = stamp_ns(msg->header.stamp);
      if (msg->header.frame_id == "map" && msg->width && msg->height && !msg->data.empty() &&
        time > guard_scan_stamp_)
      {
        guard_scan_stamp_ = time;
        guard_scan_received_ = Clock::now();
      }
    });
}

bool TaskExecutor::costmap_clear()
{
  const auto current = now().nanoseconds();
  const auto fresh_stamp = [current](int64_t stamp, int64_t limit) {
      return stamp > 0 && current - stamp >= -25000000 && current - stamp <= limit;
    };
  if (!guard_costmap_ || Clock::now() - guard_costmap_received_ > 750ms ||
    Clock::now() - guard_scan_received_ > 500ms || !fresh_stamp(guard_scan_stamp_, 500000000) ||
    !fresh_stamp(stamp_ns(guard_costmap_->header.stamp), 750000000))
  {
    return false;
  }
  const auto & grid = *guard_costmap_;
  const auto & info = grid.info;
  const auto & origin = info.origin;
  if (grid.header.frame_id != "map" || !info.width || info.width > 4096 ||
    !info.height || info.height > 4096 || grid.data.size() != info.width * info.height ||
    !std::isfinite(info.resolution) || info.resolution < 0.01 || info.resolution > 0.2 ||
    origin.orientation.x != 0 || origin.orientation.y != 0 || origin.orientation.z != 0 ||
    std::abs(origin.orientation.w) != 1)
  {
    return false;
  }
  geometry_msgs::msg::TransformStamped pose;
  try {
    pose = guard_tf_->lookupTransform(grid.header.frame_id, "base_link", tf2::TimePointZero);
  } catch (const tf2::TransformException &) {
    return false;
  }
  if (!fresh_stamp(stamp_ns(pose.header.stamp), 250000000)) {
    return false;
  }
  const auto x = (pose.transform.translation.x - origin.position.x) / info.resolution;
  const auto y = (pose.transform.translation.y - origin.position.y) / info.resolution;
  // Enclose the footprint and a near-obstacle margin for translation or yaw.
  const auto radius = 0.55 / info.resolution + 0.71;
  if (!std::isfinite(x) || !std::isfinite(y) || x - radius < 0 || y - radius < 0 ||
    x + radius >= info.width || y + radius >= info.height)
  {
    return false;
  }
  for (unsigned row = y - radius; row <= static_cast<unsigned>(y + radius); ++row) {
    for (unsigned col = x - radius; col <= static_cast<unsigned>(x + radius); ++col) {
      const auto cell = grid.data[row * info.width + col];
      if ((cell < 0 || cell >= 99) && std::hypot(col + 0.5 - x, row + 0.5 - y) <= radius) {
        return false;
      }
    }
  }
  return true;
}

void TaskExecutor::stop_teleop()
{
  if (!teleop_) {
    return;
  }
  teleop_.reset();
  const auto revoke = allocate_epoch();
  if (revoke) {
    highest_epoch_ = revoke;
    authorize(revoke, Authorization::NONE);
  }
}

void TaskExecutor::tick_teleop()
{
  if (!teleop_) {
    return;
  }
  const auto & session = *teleop_;
  if (Clock::now() >= session.deadline || now().nanoseconds() < last_ros_ns_ ||
    !fresh(lease_, lease_timeout_) || !lease_->message.active ||
    lease_->message.lease_id != session.lease_id || lease_->message.lease_epoch != session.lease_epoch ||
    lease_->message.revision != session.control_revision || lease_->message.principal != session.principal ||
    !fresh(guard_, guard_timeout) || !guard_->message.teleop_clear ||
    !fresh(drive_, drive_timeout_) || !drive_->message.healthy || estop() ||
    !fresh(arbiter_, drive_timeout_) || !arbiter_->message.health_fresh || !arbiter_->message.drive_healthy ||
    arbiter_->message.lease_epoch > session.authorization_epoch ||
    (arbiter_->message.lease_epoch == session.authorization_epoch &&
      arbiter_->message.source != Authorization::TELEOP))
  {
    stop_teleop();
    return;
  }
  authorize(session.authorization_epoch, Authorization::TELEOP);
}

const char * TaskExecutor::teleop_request(const srv::Teleop::Request & request)
{
  using Request = srv::Teleop::Request;
  const auto age = now().nanoseconds() - stamp_ns(request.stamp);
  if (request.vehicle_id != vehicle_id_ || request.teleop_id.size() != 36 || age < -25000000 ||
    age >= std::chrono::nanoseconds(command_timeout).count())
  {
    return "INVALID_ARGUMENT";
  }
  const auto guard_clear = fresh(guard_, guard_timeout) && guard_->message.teleop_clear;
  tick_teleop();
  if (!fresh(lease_, lease_timeout_) || !lease_->message.active ||
    lease_->message.principal != request.principal || lease_->message.lease_id != request.lease_id ||
    lease_->message.lease_epoch != request.lease_epoch)
  {
    return "LEASE_EXPIRED";
  }
  if (lease_->message.revision != request.expected_revision) {
    return "STALE_REVISION";
  }
  const bool own = teleop_ && teleop_->id == request.teleop_id &&
    teleop_->principal == request.principal && teleop_->lease_epoch == request.lease_epoch;
  if (request.operation == Request::STOP) {
    if (own) {
      stop_teleop();
    }
    return nullptr;
  }
  if (business_ && programs_->busy()) {
    return "PROGRAM_BUSY";
  }
  if (estop()) {
    return "ESTOP_ACTIVE";
  }
  if (!guard_clear) {
    return "TELEOP_BLOCKED";
  }
  if (request.operation == Request::START) {
    if (own) {
      return nullptr;
    }
    if (request.lookup_only) {
      return "TELEOP_INACTIVE";
    }
    if (teleop_ || attempt_ || (maps_ && maps_->busy())) {
      return "TELEOP_BUSY";
    }
    if (storage_failed_ || recovery_required_ || !stopped() ||
      !fresh(arbiter_, drive_timeout_) || !arbiter_->message.health_fresh ||
      !arbiter_->message.standstill_confirmed || arbiter_->message.state != Arbiter::LOCKED ||
      arbiter_->message.source != Authorization::NONE || !allocate_epoch())
    {
      return "NOT_READY";
    }
    highest_epoch_ = allocate_epoch();
    teleop_.emplace(TeleopSession{request.teleop_id, request.principal, request.lease_id,
        request.lease_epoch, request.expected_revision, highest_epoch_, 0, 0., 0.,
        Clock::now() + command_timeout});
    authorize(highest_epoch_, Authorization::TELEOP);
    return nullptr;
  }
  if (request.operation != Request::COMMAND || !request.sequence ||
    !std::isfinite(request.linear_x_mps) || !std::isfinite(request.angular_z_radps) ||
    request.linear_x_mps > 0.25 || request.linear_x_mps < -0.15 ||
    std::abs(request.angular_z_radps) > 0.50)
  {
    return "INVALID_ARGUMENT";
  }
  if (!own) {
    return "TELEOP_INACTIVE";
  }
  auto & session = *teleop_;
  if (request.sequence < session.sequence || (!session.sequence && request.sequence != 1)) {
    return "TELEOP_STALE_COMMAND";
  }
  if (request.sequence == session.sequence) {
    return request.linear_x_mps == session.linear && request.angular_z_radps == session.angular ?
           nullptr : "ID_CONFLICT";
  }
  session.sequence = request.sequence;
  session.linear = request.linear_x_mps;
  session.angular = request.angular_z_radps;
  session.deadline = Clock::now() + command_timeout - std::chrono::nanoseconds(std::max<int64_t>(0, age));
  DirectCommand command;
  command.lease_epoch = session.authorization_epoch;
  command.seq = session.sequence;
  command.deadman = true;
  command.command.header.stamp = request.stamp;
  command.command.header.frame_id = "base_link";
  command.command.twist.linear.x = session.linear;
  command.command.twist.angular.z = session.angular;
  teleop_velocity_->publish(command);
  return nullptr;
}
}
