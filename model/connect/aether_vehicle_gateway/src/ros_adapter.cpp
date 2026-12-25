#include "aether_vehicle_gateway/ros_adapter.hpp"

#include <chrono>
#include <cmath>
#include <utility>

namespace aether_vehicle_gateway
{
namespace
{
using namespace std::chrono_literals;

std::string diagnostic_parameter(rclcpp::Node & node, const char * name, const char * fallback)
{
  rcl_interfaces::msg::ParameterDescriptor descriptor;
  descriptor.read_only = true;
  return node.declare_parameter<std::string>(name, fallback, descriptor);
}

template<class Service>
std::shared_ptr<typename Service::Response> call(
  rclcpp::Client<Service> & client, const typename Service::Request & request,
  std::chrono::milliseconds timeout = 1200ms)
{
  auto promise = client.async_send_request(std::make_shared<typename Service::Request>(request));
  if (promise.wait_for(timeout) != std::future_status::ready) {
    client.remove_pending_request(promise);
    return {};
  }
  return promise.get();
}

std::int64_t nanoseconds(const builtin_interfaces::msg::Time & stamp)
{
  return static_cast<std::int64_t>(stamp.sec) * 1000000000 + stamp.nanosec;
}

template<class T>
void update(std::optional<T> & current, const T & incoming)
{
  if (!current || nanoseconds(incoming.stamp) > nanoseconds(current->stamp)) {
    current = incoming;
  }
}

void update_odom(std::optional<nav_msgs::msg::Odometry> & current,
  const nav_msgs::msg::Odometry & incoming)
{
  if (!current || nanoseconds(incoming.header.stamp) > nanoseconds(current->header.stamp)) {
    current = incoming;
  }
}
}

RosAdapter::RosAdapter() : Node("aether_vehicle_gateway"),
  battery_(DiagnosticSource{
    diagnostic_parameter(*this, "battery_diagnostic_name", "track_sdk/serial"),
    diagnostic_parameter(*this, "battery_hardware_id", "STM32")})
{
  const auto reliable = rclcpp::QoS(10).reliable();
  // Display only. Never derive navigation or drive permissions from this heartbeat.
  const DiagnosticSource lidar{"aether/lidar_pipeline",
    diagnostic_parameter(*this, "lidar_diagnostic_id", "airy_lidar")};
  using Diagnostics = diagnostic_msgs::msg::DiagnosticArray;
  diagnostics_ = create_subscription<Diagnostics>("/diagnostics", reliable,
    [this, lidar](Diagnostics::ConstSharedPtr incoming) {
      for (const auto & status : incoming->status) {
        if (!lidar.matches(status)) {
          std::lock_guard lock(mutex_);
          battery_.update(status, nanoseconds(incoming->header.stamp), now().nanoseconds(),
            std::chrono::steady_clock::now());
          continue;
        }
        const auto & detail = status.message;
        using Status = diagnostic_msgs::msg::DiagnosticStatus;
        std::string state = "UNKNOWN";
        if (status.level == Status::OK && detail == "READY") {
          state = "READY";
        } else if (status.level == Status::WARN && detail.starts_with("STARTING")) {
          state = "STARTING";
        } else if (status.level == Status::WARN && detail == "EMPTY: pointcloud_filter") {
          state = "EMPTY";
        } else if (status.level == Status::ERROR) {
          state = detail.starts_with("STALE:") ? "STALE" : "NOT_READY";
        }
        std::lock_guard lock(mutex_);
        state_.lidar = std::move(state);
        state_.lidar_detail = detail;
        lidar_received_ = std::chrono::steady_clock::now();
      }
    });
  readiness_ = create_subscription<Ready>("/task_executor/readiness", reliable,
    [this](Ready::ConstSharedPtr incoming) {
      std::lock_guard lock(mutex_);
      if (state_.ready &&
        (incoming->binding.coordinate_epoch < state_.ready->binding.coordinate_epoch ||
        nanoseconds(incoming->stamp) <= nanoseconds(state_.ready->stamp)))
      {
        return;
      }
      if (!state_.ready || state_.ready->binding != incoming->binding) {
        state_.binding_since_ns = nanoseconds(incoming->stamp);
        state_.pose.reset();
      }
      if (!state_.ready || state_.ready->binding != incoming->binding ||
        nanoseconds(incoming->stamp) - nanoseconds(state_.ready->stamp) > 800000000 ||
        state_.ready->localization_method != incoming->localization_method ||
        !incoming->localization_ready || !incoming->tf_ready ||
        !state_.ready->localization_ready || !state_.ready->tf_ready)
      {
        state_.match_quality.reset();
        quality_since_ns_ = std::chrono::duration_cast<std::chrono::nanoseconds>(
          std::chrono::system_clock::now().time_since_epoch()).count();
      }
      state_.ready = *incoming;
    });
  // Float32 has no Header. Reject queued pre-session samples by the DDS
  // source timestamp and bound freshness independently on a monotonic clock.
  quality_ = create_subscription<std_msgs::msg::Float32>(
    "/lidar_odometry/pose_quality", rclcpp::SensorDataQoS().keep_last(1),
    [this](std_msgs::msg::Float32::ConstSharedPtr msg, const rclcpp::MessageInfo & info) {
      std::lock_guard lock(mutex_);
      const auto source = info.get_rmw_message_info().source_timestamp;
      if (!state_.ready || !state_.ready->localization_ready || !state_.ready->tf_ready ||
        source <= quality_since_ns_) {return;}
      quality_since_ns_ = source;
      const auto age = std::chrono::system_clock::now().time_since_epoch() -
        std::chrono::nanoseconds(source);
      if (age < 0ns || age > 500ms || !std::isfinite(msg->data) || msg->data < 0 || msg->data > 1) {
        state_.match_quality.reset();
        return;
      }
      state_.quality_received = std::chrono::steady_clock::now() - age;
      state_.match_quality = msg->data;
    });
  arbiter_ = create_subscription<Arbiter>("/control/arbiter_status", reliable,
    [this](Arbiter::ConstSharedPtr incoming) {
      std::lock_guard lock(mutex_);
      update(state_.arbiter, *incoming);
    });
  drive_ = create_subscription<Drive>("/control/drive_safety", reliable,
    [this](Drive::ConstSharedPtr incoming) {
      std::lock_guard lock(mutex_);
      if (!state_.drive || nanoseconds(incoming->stamp) > nanoseconds(state_.drive->stamp)) {
        state_.drive_received = std::chrono::steady_clock::now();
        state_.drive = *incoming;
      }
    });
  odom_ = create_subscription<Odom>("/odom", rclcpp::SensorDataQoS(),
    [this](Odom::ConstSharedPtr incoming) {
      std::lock_guard lock(mutex_);
      update_odom(state_.odom, *incoming);
    });
  pose_ = create_subscription<Odom>("/state_estimation/pose", rclcpp::SensorDataQoS(),
    [this](Odom::ConstSharedPtr incoming) {
      std::lock_guard lock(mutex_);
      if (nanoseconds(incoming->header.stamp) > state_.binding_since_ns) {
        update_odom(state_.pose, *incoming);
      }
    });
  task_ = create_subscription<TaskView>("/task_executor/view",
    rclcpp::QoS(64).reliable().transient_local(), [this](TaskView::ConstSharedPtr incoming) {
      std::lock_guard lock(mutex_);
      state_.task = *incoming;
      if (state_.updates.size() == 256) {
        state_.updates.pop_front();
        state_.events_lost = true;
      }
      state_.updates.push_back(*incoming);
    });
  leases_ = create_publisher<Lease>("/task_executor/control_lease", rclcpp::QoS(1).reliable());
  navigation_activity_ = create_subscription<NavigationActivity>(
    "/task_executor/navigation_activity", rclcpp::QoS(1).reliable(),
    [this](NavigationActivity::ConstSharedPtr incoming) {
      std::lock_guard lock(mutex_);
      update(state_.navigation_activity, *incoming);
    });
  program_ = create_subscription<Program>("/aether_task_executor/program_state",
    rclcpp::QoS(1).reliable().transient_local(), [this](Program::ConstSharedPtr incoming) {
      std::lock_guard lock(mutex_);
      update(state_.program, *incoming);
    });
  program_action_ = create_client<ProgramAction>("/aether_task_executor/program_action");
  mutate_ = create_client<Mutate>("/aether_task_executor/mutate");
  get_ = create_client<Get>("/aether_task_executor/get");
  reset_ = create_client<Reset>("/control/reset_estop_checked");
  soft_estop_ = create_client<SoftEstop>("/control/set_soft_estop");
  control_mode_ = create_publisher<std_msgs::msg::UInt8>(
    "/chassis/control_mode", rclcpp::QoS(1).reliable().durability_volatile());
  teleop_ = create_client<Teleop>("/aether_task_executor/teleop");
  set_vision_ = create_client<SetVision>("/aether_task_executor/set_vision");
  vision_view_ = create_subscription<VisionView>(
    "/aether_task_executor/vision_state", rclcpp::QoS(1).reliable(),
    [this](VisionView::ConstSharedPtr incoming) {
      std::lock_guard lock(mutex_);
      update(state_.vision, *incoming);
    });
  follow_path_enabled_ = declare_parameter("enable_follow_path", false);
  if (declare_parameter("enable_fleet_follow", false)) {
    fleet_follow_ = create_client<FleetFollow>("/aether_task_executor/fleet_follow");
  }
}

bool RosAdapter::fleet_follow_ready() const
{
  return fleet_follow_ && fleet_follow_->service_is_ready();
}

std::shared_ptr<RosAdapter::FleetFollow::Response> RosAdapter::fleet_follow(const FleetFollow::Request & request)
{
  return fleet_follow_ready() ? call(*fleet_follow_, request) : nullptr;
}

RosAdapter::State RosAdapter::sample(bool drain_updates)
{
  std::lock_guard lock(mutex_);
  State result;
  const auto received = std::chrono::steady_clock::now();
  result.battery_pct = battery_.read(now().nanoseconds(), received);
  if (received - lidar_received_ < 2s) {
    result.lidar = state_.lidar;
    result.lidar_detail = state_.lidar_detail;
  }
  result.ready = state_.ready;
  result.arbiter = state_.arbiter;
  result.drive = state_.drive;
  result.drive_received = state_.drive_received;
  result.odom = state_.odom;
  result.pose = state_.pose;
  result.match_quality = state_.match_quality;
  result.quality_received = state_.quality_received;
  result.task = state_.task;
  result.program = state_.program;
  result.navigation_activity = state_.navigation_activity;
  result.vision = state_.vision;
  result.binding_since_ns = state_.binding_since_ns;
  if (drain_updates) {
    result.updates.swap(state_.updates);
    result.events_lost = std::exchange(state_.events_lost, false);
  }
  return result;
}

std::optional<std::int64_t> RosAdapter::age_ms(const builtin_interfaces::msg::Time & stamp)
{
  const auto sampled = nanoseconds(stamp);
  const auto age = now().nanoseconds() - sampled;
  if (sampled <= 0 || age < 0) {
    return std::nullopt;
  }
  return age / 1000000;
}

void RosAdapter::publish_lease(Lease lease)
{
  lease.stamp = now();
  if (rclcpp::ok()) {
    leases_->publish(lease);
  }
}

std::shared_ptr<RosAdapter::Mutate::Response> RosAdapter::mutate(const Mutate::Request & request)
{
  return mutate_->service_is_ready() ? call<Mutate>(*mutate_, request) : nullptr;
}

std::shared_ptr<RosAdapter::Get::Response> RosAdapter::get(
  const std::string & vehicle_id, const std::string & task_id)
{
  Get::Request request;
  request.vehicle_id = vehicle_id;
  request.task_id = task_id;
  return get_->service_is_ready() ? call<Get>(*get_, request) : nullptr;
}

bool RosAdapter::mutate_ready() const {return mutate_->service_is_ready();}

bool RosAdapter::program_ready() const {return program_action_->service_is_ready();}

std::shared_ptr<RosAdapter::ProgramAction::Response> RosAdapter::program_action(
  const ProgramAction::Request & request)
{
  return program_ready() ? call(*program_action_, request) : nullptr;
}

bool RosAdapter::reset_ready() const {return reset_->service_is_ready();}

bool RosAdapter::soft_estop_ready() const {return soft_estop_->service_is_ready();}

std::shared_ptr<RosAdapter::SoftEstop::Response> RosAdapter::set_soft_estop(
  std::uint64_t generation, bool active, int64_t until_ns)
{
  SoftEstop::Request request;
  request.expected_estop_generation = generation;
  request.active = active;
  request.continue_until_ns = until_ns;
  auto response = call<SoftEstop>(*soft_estop_, request);
  if (response) {
    std::lock_guard lock(mutex_);
    update(state_.arbiter, response->status);
  }
  return response;
}

void RosAdapter::publish_control_mode(uint8_t value)
{
  std_msgs::msg::UInt8 mode;
  mode.data = value;
  control_mode_->publish(mode);
}

bool RosAdapter::teleop_ready() const {return teleop_->service_is_ready();}

bool RosAdapter::vision_ready() const {return set_vision_->service_is_ready();}

std::shared_ptr<RosAdapter::SetVision::Response> RosAdapter::set_vision(SetVision::Request request)
{
  request.stamp = now();
  return vision_ready() ? call<SetVision>(*set_vision_, request, 250ms) : nullptr;
}
bool RosAdapter::follow_path_enabled() const {return follow_path_enabled_;}

std::shared_ptr<RosAdapter::Teleop::Response> RosAdapter::teleop(Teleop::Request request)
{
  request.stamp = now();
  return teleop_->service_is_ready() ? call<Teleop>(*teleop_, request, 200ms) : nullptr;
}

std::shared_ptr<RosAdapter::Reset::Response> RosAdapter::reset_estop(std::uint64_t generation, bool clear_app_soft, const std::string & continue_id)
{
  Reset::Request request;
  request.clear_app_soft = clear_app_soft;
  request.continue_request_id = continue_id;
  request.expected_estop_generation = generation;
  auto response = call<Reset>(*reset_, request);
  if (response) {
    std::lock_guard lock(mutex_);
    update(state_.arbiter, response->status);
  }
  return response;
}
}
