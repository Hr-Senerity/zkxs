#include "livox_sdk/component.hpp"
#include "livox_sdk/session.hpp"

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>

#include <condition_variable>
#include <mutex>
#include <utility>

namespace livox {
namespace {
using namespace std::chrono_literals;
using Diagnostics = diagnostic_msgs::msg::DiagnosticArray;
using Status = diagnostic_msgs::msg::DiagnosticStatus;

void pause(std::stop_token stop, std::chrono::milliseconds duration) {
  std::mutex mutex;
  std::unique_lock lock(mutex);
  std::condition_variable_any{}.wait_for(lock, stop, duration, [] { return false; });
}

void report(const rclcpp::Publisher<Diagnostics>::SharedPtr &publisher,
            const rclcpp::Clock::SharedPtr &clock, std::uint8_t level,
            const std::string &message, const Session *session = nullptr) {
  Diagnostics diagnostics;
  diagnostics.header.stamp = clock->now();
  auto &status = diagnostics.status.emplace_back();
  status.name = "livox_sdk/device";
  status.hardware_id = "livox_mid360s";
  status.level = level;
  status.message = message;
  if (session) {
    auto add = [&](const char *key, const std::string &value) {
      auto &item = status.values.emplace_back();
      item.key = key;
      item.value = value;
    };
    add("sn", session->link.device.serial);
    add("ip", session->link.device.ip);
    add("interface", session->link.interface);
    add("work_state", std::to_string(session->link.work_state.load()));
    add("lidar_diag_status", std::to_string(session->link.device_status.load()));
    add("time_type", std::to_string(session->time_type.load()));
    add("clouds", std::to_string(session->clouds.load()));
    add("imu_samples", std::to_string(session->samples.load()));
    add("invalid_packets", std::to_string(session->link.rejected.load()));
    add("discarded_samples_or_frames", std::to_string(session->discarded.load()));
  }
  publisher->publish(diagnostics);
}
}  // namespace

Mid360sComponent::Mid360sComponent(const rclcpp::NodeOptions &options)
    : Node("livox_sdk", options) {
  rcl_interfaces::msg::ParameterDescriptor descriptor;
  descriptor.read_only = true;
  const auto config = load_config(declare_parameter<std::string>("config_path",
      ament_index_cpp::get_package_share_directory("livox_sdk") + "/config/mid360s.yaml", descriptor));
  const auto interface = declare_parameter<std::string>("host_interface", "", descriptor);
  auto points = create_publisher<Cloud>(
      declare_parameter<std::string>("point_cloud_topic", "/lidar/points_raw", descriptor),
      rclcpp::QoS(2).best_effort());
  auto imu = create_publisher<Imu>(
      declare_parameter<std::string>("imu_topic", "/lidar/imu_raw", descriptor),
      rclcpp::QoS(100).reliable());
  auto diagnostic = create_publisher<Diagnostics>("/diagnostics", 10);
  auto clock = get_clock();
  auto logger = get_logger();
  Outputs output{
    [clock] { return clock->now().nanoseconds(); },
    [points](Cloud::UniquePtr msg) { points->publish(std::move(msg)); },
    [imu](Imu::UniquePtr msg) { imu->publish(std::move(msg)); }};
  // Capture only owned handles. jthread requests cancellation and joins before
  // Node destruction, including during unload from a shared component manager.
  auto context = get_node_base_interface()->get_context();
  worker_ = std::jthread([config, interface, diagnostic, clock, logger, output, context](std::stop_token stop) {
    while (!stop.stop_requested() && rclcpp::ok(context)) {
      try {
        const auto result = discover(config.host_ip, config.serial, stop, interface);
        if (stop.stop_requested()) break;
        if (!result.device) {
          report(diagnostic, clock, Status::WARN, result.reason);
          pause(stop, 1s);
          continue;
        }
        Session session(config, result, output);
        while (!stop.stop_requested() && rclcpp::ok(context)) {
          auto state = session.health();
          if (state == Health::stale) {
            report(diagnostic, clock, Status::ERROR, "point cloud or IMU timed out", &session);
            break;
          }
          const bool ready = state == Health::ready;
          report(diagnostic, clock, ready ? Status::OK : Status::WARN,
                 ready ? "READY" : "waiting for point cloud and IMU", &session);
          pause(stop, 500ms);
        }
      } catch (const std::exception &error) {
        if (stop.stop_requested() || !rclcpp::ok(context)) break;
        RCLCPP_ERROR(logger, "%s", error.what());
        try {
          report(diagnostic, clock, Status::ERROR, error.what());
        } catch (const std::exception &failure) {
          RCLCPP_ERROR(logger, "MID-360S diagnostics failed: %s", failure.what());
        }
      }
      pause(stop, 500ms);
    }
  });
}

}  // namespace livox

RCLCPP_COMPONENTS_REGISTER_NODE(livox::Mid360sComponent)
