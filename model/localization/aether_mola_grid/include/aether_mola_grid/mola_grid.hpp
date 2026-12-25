#pragma once

#include <chrono>
#include <condition_variable>
#include <filesystem>
#include <mutex>
#include <optional>

#include "mola_msgs/srv/map_load.hpp"
#include "mola_msgs/srv/map_save.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "tf2_ros/buffer.hpp"
#include "tf2_ros/transform_listener.hpp"
#include "aether_mola_grid/grid_data.hpp"
#include "aether_mola_grid/srv/map_version.hpp"

namespace aether_mola_grid
{
class MolaGrid : public rclcpp::Node
{
public:
  MolaGrid();

private:
  using Cloud = sensor_msgs::msg::PointCloud2;
  using Grid = nav_msgs::msg::OccupancyGrid;
  using MapVersion = srv::MapVersion;
  using Trigger = std_srvs::srv::Trigger;
  using Clock = std::chrono::steady_clock;

  struct Scan
  {
    Cloud::ConstSharedPtr message;
    int64_t stamp;
    Clock::time_point expires;
    uint64_t epoch;
  };

  struct MolaRequest
  {
    std::mutex mutex;
    std::condition_variable ready;
    bool finished{false}, timed_out{false};
    std::string error;
  };

  void on_scan(Cloud::ConstSharedPtr message);
  void process_scan();
  void publish_map();
  void publish_locked();
  void discard_scans_locked();
  void replace_grid_locked(Geometry geometry, Cells cells, bool frozen);
  void require_idle_mola();
  template<class Service>
  void call_mola(
    const typename rclcpp::Client<Service>::SharedPtr & client,
    const std::filesystem::path & map_path, const std::filesystem::path & late_cleanup = {});
  void save_map(const MapVersion::Request & request, MapVersion::Response & response);
  void load_map(const MapVersion::Request & request, MapVersion::Response & response);
  void new_map(Trigger::Response & response);
  void pause_map(Trigger::Response & response);

  static constexpr Geometry empty_geometry_{1, 1, live_resolution, 0., 0.};
  Geometry geometry_{empty_geometry_};
  ScanLimits limits_;
  std::string map_frame_, sensor_frame_;
  std::filesystem::path root_;
  size_t max_cloud_bytes_;
  double tf_wait_s_, mola_timeout_s_;

  std::mutex mutex_;
  uint64_t epoch_{0};
  int64_t stamp_floor_{0}, last_stamp_{0};
  std::optional<Scan> pending_scan_;
  bool seeded_{false}, frozen_{false}, switching_{false}, dirty_{true}, load_unconfirmed_{false};
  Cells cells_;
  builtin_interfaces::msg::Time map_time_;
  std::shared_ptr<MolaRequest> pending_call_;

  rclcpp::CallbackGroup::SharedPtr worker_, operations_, replies_;
  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  rclcpp::Publisher<Grid>::SharedPtr publisher_;
  rclcpp::Subscription<Cloud>::SharedPtr subscriber_;
  rclcpp::TimerBase::SharedPtr scan_timer_, map_timer_;
  rclcpp::Client<mola_msgs::srv::MapSave>::SharedPtr save_client_;
  rclcpp::Client<mola_msgs::srv::MapLoad>::SharedPtr load_client_;
  rclcpp::Service<MapVersion>::SharedPtr save_server_, load_server_;
  rclcpp::Service<Trigger>::SharedPtr new_server_;
  rclcpp::Service<Trigger>::SharedPtr pause_server_;
};
}
