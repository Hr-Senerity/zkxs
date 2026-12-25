#include "aether_task_executor/map_coordinator.hpp"

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <deque>
#include <mutex>
#include <numbers>
#include <thread>

#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <map_msgs/msg/occupancy_grid_update.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <aether_velocity_arbiter/msg/arbiter_status.hpp>
#include <aether_velocity_arbiter/msg/drive_safety.hpp>
#include <aether_velocity_arbiter/msg/speed_authorization.hpp>
#include <mola_msgs/srv/mola_runtime_param_set.hpp>
#include <mola_msgs/srv/mola_runtime_param_get.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <aether_mola_grid/srv/map_version.hpp>
#include <yaml-cpp/yaml.h>

namespace aether_task_executor
{
namespace
{
using namespace std::chrono_literals;
using Binding = msg::MapBinding;
using Grid = nav_msgs::msg::OccupancyGrid;
using Odom = nav_msgs::msg::Odometry;
using Drive = aether_velocity_arbiter::msg::DriveSafety;
using Arbiter = aether_velocity_arbiter::msg::ArbiterStatus;
using Version = aether_mola_grid::srv::MapVersion;
using Mode = mola_msgs::srv::MolaRuntimeParamSet;
using ModeGet = mola_msgs::srv::MolaRuntimeParamGet;
using Trigger = std_srvs::srv::Trigger;
constexpr auto lo_module = "mola::LidarOdometry:lidar_odom";
using Time = builtin_interfaces::msg::Time;
namespace fs = std::filesystem;

std::int64_t ns(const Time & stamp)
{
  return static_cast<std::int64_t>(stamp.sec) * 1000000000 + stamp.nanosec;
}

bool map_part(std::string_view value)
{
  return !value.empty() && value.size() <= 64 && std::ranges::all_of(value, [](unsigned char c) {
      return (c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') ||
             (c >= '0' && c <= '9') || c == '-' || c == '_';
    });
}

bool bundle(const fs::path & path)
{
  if (!fs::is_directory(path) || fs::is_symlink(path)) {
    return false;
  }
  for (const auto * name : {"map.yaml", "map.pgm", "mola.mm", "mola.simplemap", "manifest.json"}) {
    const auto item = path / name;
    if (fs::is_symlink(item) || !fs::is_regular_file(item)) {
      return false;
    }
  }
  return true;
}

template<class Service>
auto request_response(std::mutex & mutex, rclcpp::Client<Service> & service,
  std::shared_ptr<typename Service::Request> value, std::stop_token stop,
  std::chrono::steady_clock::time_point deadline = std::chrono::steady_clock::now() + 35s,
  const char * timeout = "UPSTREAM_TIMEOUT")
{
  using Clock = std::chrono::steady_clock;
  if (!service.service_is_ready()) {
    throw std::runtime_error("UPSTREAM_UNAVAILABLE");
  }
  if (Clock::now() >= deadline) {throw std::runtime_error(timeout);}
  // Serialize only submission with business invalidation, never wait under this lock.
  auto future = [&] {
      std::lock_guard lock(mutex);
      if (stop.stop_requested()) {throw std::runtime_error("INTERRUPTED");}
      if (Clock::now() >= deadline) {throw std::runtime_error(timeout);}
      return service.async_send_request(value);
    }();
  while (!stop.stop_requested() && rclcpp::ok() && std::chrono::steady_clock::now() < deadline) {
    if (future.wait_until(std::min(deadline, Clock::now() + 100ms)) == std::future_status::ready) {
      if (stop.stop_requested() || Clock::now() >= deadline) {break;}
      return future.get();
    }
  }
  service.remove_pending_request(future);
  if (stop.stop_requested()) {throw std::runtime_error("INTERRUPTED");}
  throw std::runtime_error(timeout);
}

template<class Service>
bool request(std::mutex & mutex, rclcpp::Client<Service> & service,
  std::shared_ptr<typename Service::Request> value, std::stop_token stop)
{
  return request_response(mutex, service, value, stop)->success;
}

}

struct MapCoordinator::Impl
{
  explicit Impl(rclcpp::Node & node) : ros(node),
    root(node.declare_parameter("map_root", std::string("/workspace/aether/maps/mola_grid"))),
    mode_control(node.declare_parameter("enable_localization_mode_control", false))
  {
    if (!root.is_absolute()) {
      throw std::invalid_argument("map_root must be absolute");
    }
    binding.coordinate_epoch = static_cast<std::uint64_t>(ros.now().nanoseconds());
    tf = std::make_shared<tf2_ros::Buffer>(ros.get_clock());
    listener = std::make_unique<tf2_ros::TransformListener>(*tf, ros.shared_from_this(), false);
    session = ros.create_subscription<msg::Readiness>(
      "/localization/session_readiness", rclcpp::QoS(1).reliable(),
      [this](msg::Readiness::ConstSharedPtr message) {
        const auto & scope = message->binding;
        const auto age = age_ms(message->stamp);
        if (!age || *age > 1000 || scope.kind != Binding::LOCALIZATION_SESSION ||
          !scope.coordinate_epoch || scope.coordinate_epoch >
          static_cast<std::uint64_t>(ns(message->stamp)) || scope.localization_session_id.empty() ||
          scope.localization_session_id.size() > 64 ||
          !scope.map_id.empty() || !scope.version.empty())
        {
          return;
        }
        std::lock_guard lock(mutex);
        if (session_closed || (session_ready && ns(message->stamp) <= ns(session_ready->stamp))) {
          return;
        }
        if (!session_ready || session_ready->binding != scope) {
          if (running) {
            return;
          }
          ++binding.coordinate_epoch;
          binding.kind = scope.kind;
          binding.localization_session_id = scope.localization_session_id;
          // The session authority uses its ROS start time as the source epoch.
          pose_after = map_after = static_cast<std::int64_t>(scope.coordinate_epoch);
          live_grid_after = map_after;
          if (grid && ns(grid->header.stamp) <= map_after) {
            grid.reset();
          }
        }
        session_ready = std::move(message);
      });
    map = ros.create_subscription<Grid>("/map", rclcpp::QoS(1).reliable().transient_local(),
      [this](Grid::ConstSharedPtr message) {
        std::lock_guard lock(mutex);
        if (message->header.frame_id == "map" && ns(message->header.stamp) > 0 &&
          (!grid || ns(message->header.stamp) > ns(grid->header.stamp)) &&
          (binding.kind != Binding::LOCALIZATION_SESSION || ns(message->header.stamp) > map_after))
        {
          if (binding.kind == Binding::SAVED_MAP && !map_digest.empty() &&
            ns(message->info.map_load_time) != map_after)
          {
            map_digest_revoked = true;
          }
          grid = std::move(message);
        }
      });
    scans = ros.create_subscription<sensor_msgs::msg::PointCloud2>(
      "/lidar_odometry/deskewed_scan_points", rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr message) {
        if (message->header.frame_id == "map" && message->width && message->height) {
          std::lock_guard lock(mutex);
          samples.push_back(message->header.stamp);
          if (samples.size() > 8) {
            samples.pop_front();
          }
        }
      });
    for (const auto * name : {"global", "local"}) {
      const std::string prefix = "/" + std::string(name) + "_costmap/";
      const bool global = std::string_view(name) == "global";
      maps.push_back(ros.create_subscription<Grid>(prefix + "costmap",
          rclcpp::QoS(1).reliable().transient_local(), [this, global](Grid::ConstSharedPtr msg) {
            std::lock_guard lock(mutex);
            (global ? global_cost : local_cost) = msg->header.stamp;
          }));
      updates.push_back(ros.create_subscription<map_msgs::msg::OccupancyGridUpdate>(
          prefix + "costmap_updates", rclcpp::QoS(4).reliable(),
          [this, global](map_msgs::msg::OccupancyGridUpdate::ConstSharedPtr msg) {
            std::lock_guard lock(mutex);
            (global ? global_cost : local_cost) = msg->header.stamp;
          }));
    }
    pose_sub = ros.create_subscription<Odom>("/state_estimation/pose", rclcpp::SensorDataQoS(),
      [this](Odom::ConstSharedPtr value) {std::lock_guard lock(mutex); pose = std::move(value);});
    ready_pub = ros.create_publisher<msg::Readiness>("/task_executor/readiness", 1);
    view_pub = ros.create_publisher<msg::MapView>(
      "/task_executor/map_view", rclcpp::QoS(1).reliable().transient_local());
    initial = ros.create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>(
      "/initialpose", rclcpp::QoS(1).reliable());
    save = ros.create_client<Version>("/aether_mola_grid/save_map");
    load = ros.create_client<Version>("/aether_mola_grid/load_map");
    mode = ros.create_client<Mode>("/mola_runtime_param_set");
    if (mode_control) {
      mode_get = ros.create_client<ModeGet>("/mola_runtime_param_get");
      new_grid = ros.create_client<Trigger>("/aether_mola_grid/new_map");
      pause_grid = ros.create_client<Trigger>("/aether_mola_grid/pause_map");
    }
  }

  ~Impl()
  {
    worker.request_stop();
    if (worker.joinable()) {
      worker.join();
    }
  }

  std::optional<std::int64_t> age_ms(const Time & stamp) const
  {
    const auto value = ns(stamp);
    const auto age = ros.now().nanoseconds() - value;
    return value > 0 && age >= 0 ? std::optional<std::int64_t>(age / 1000000) : std::nullopt;
  }

  bool safely_stopped_locked() const
  {
    if (!drive || !arbiter || !drive->board_feedback || !drive->board_online ||
      !drive->state_fresh || !drive->standstill_valid || !drive->healthy || drive->emergency_stop ||
      !arbiter->health_fresh || arbiter->estop_latched || !arbiter->standstill_confirmed ||
      !drive->standstill || arbiter->state != Arbiter::LOCKED ||
      arbiter->source != aether_velocity_arbiter::msg::SpeedAuthorization::NONE)
    {
      return false;
    }
    const auto drive_age = age_ms(drive->stamp);
    const auto arbiter_age = age_ms(arbiter->stamp);
    return drive_age && *drive_age < 250 && arbiter_age && *arbiter_age < 250;
  }

  template<class Predicate>
  static void wait(std::stop_token token, std::chrono::seconds duration, Predicate predicate,
    const char * error)
  {
    auto until = std::chrono::steady_clock::now() + duration;
    do {
      if (token.stop_requested() || !rclcpp::ok()) {
        throw std::runtime_error("INTERRUPTED");
      }
      if (predicate()) {
        return;
      }
      std::this_thread::sleep_for(70ms);
    } while (std::chrono::steady_clock::now() < until);
    throw std::runtime_error(error);
  }

  void configure(std::stop_token stop, std::string settings)
  {
    auto value = std::make_shared<Mode::Request>();
    value->parameters = "'mola::LidarOdometry:lidar_odom':\n" + std::move(settings);
    if (!request(mutex, *mode, value, stop)) {
      throw std::runtime_error("MOLA_MODE_REFUSED");
    }
  }

  bool mode_services_ready() const
  {
    return mode_control && mode->service_is_ready() && mode_get->service_is_ready() &&
           new_grid->service_is_ready() && pause_grid->service_is_ready() && load->service_is_ready();
  }

  // One deadline per confirmation, including every read and the final poll delay.
  template<class Predicate>
  void confirm_parameters(std::stop_token stop, Predicate matches)
  {
    using Clock = std::chrono::steady_clock;
    const auto deadline = Clock::now() + 35s;
    while (Clock::now() < deadline) {
      if (stop.stop_requested() || !rclcpp::ok()) {throw std::runtime_error("INTERRUPTED");}
      const auto options = request_response(mutex, *mode_get, std::make_shared<ModeGet::Request>(),
        stop, deadline, "MAP_MODE_TIMEOUT");
      if (matches(YAML::Load(options->parameters)[lo_module]) && Clock::now() < deadline) {
        return;
      }
      std::this_thread::sleep_until(std::min(deadline, Clock::now() + 70ms));
    }
    throw std::runtime_error("MAP_MODE_TIMEOUT");
  }

  void confirm_mode(std::stop_token stop, bool active, bool mapping, bool simplemap)
  {
    confirm_parameters(stop, [active, mapping, simplemap](const YAML::Node & values) {
        return values.IsMap() && values["active"].as<bool>(!active) == active &&
               values["mapping_enabled"].as<bool>(!mapping) == mapping &&
               values["generate_simplemap"].as<bool>(!simplemap) == simplemap;
      });
  }

  void change_session(std::stop_token stop, const msg::MapJob & work)
  {
    stage(stop, "PAUSING_LOCALIZATION");
    configure(stop, "  active: false\n  mapping_enabled: false\n  generate_simplemap: false\n");
    confirm_mode(stop, false, false, false);
    if (work.requested_mode == "disabled") {
      if (!request(mutex, *pause_grid, std::make_shared<Trigger::Request>(), stop)) {
        throw std::runtime_error("GRID_PAUSE_FAILED");
      }
      return;
    }
    stage(stop, "RESETTING_SESSION");
    configure(stop, "  active: false\n  reset_state: true\n");
    // MOLA acknowledges the parameter write before its worker performs reset().
    // Only initialize() republishes reset_state=false, after restoring startup flags.
    confirm_parameters(stop, [](const YAML::Node & values) {
        return values.IsMap() && !values["reset_state"].as<bool>(true);
      });
    const bool mapping = work.requested_mode == "mapping";
    configure(stop, mapping ? "  active: false\n  mapping_enabled: true\n  generate_simplemap: true\n" :
      "  active: false\n  mapping_enabled: true\n  generate_simplemap: false\n");
    confirm_mode(stop, false, true, mapping);
    const auto reset_started = ros.now().nanoseconds();
    if (!request(mutex, *new_grid, std::make_shared<Trigger::Request>(), stop)) {
      throw std::runtime_error("GRID_RESET_FAILED");
    }
    {
      std::lock_guard lock(mutex);
      check_job_locked(stop);
      binding.kind = Binding::LOCALIZATION_SESSION;
      binding.localization_session_id = work.job_id;
      pose_after = map_after = ros.now().nanoseconds();
      live_grid_after = reset_started;
      grid.reset();
      samples.clear();
      status.binding = binding;
    }
    configure(stop, "  active: true\n");
    confirm_mode(stop, true, true, mapping);
    stage(stop, "WAITING_FOR_LOCALIZATION");
    wait(stop, 30s, [this] {
        std::lock_guard lock(mutex);
        return usable_grid_locked() && readiness_locked(true).localization_ready;
      }, "MAP_MODE_TIMEOUT");
  }

  void check_job_locked(std::stop_token stop) const
  {
    if (stop.stop_requested() || !business_available) {throw std::runtime_error("INTERRUPTED");}
  }

  void stage(std::stop_token stop, std::string_view value)
  {
    std::lock_guard lock(mutex);
    check_job_locked(stop);
    status.stage = std::string(value);
  }

  msg::Readiness readiness_locked(bool initializing)
  {
    msg::Readiness output;
    output.binding = binding;
    const bool live = live_session_locked();
    if ((!live && (binding.kind != Binding::SAVED_MAP || !localized)) || !grid ||
      (running && !initializing))
    {
      return output;
    }
    const auto fresh = [this](const Time & t, std::int64_t limit) {
        auto age = age_ms(t);
        return age && *age <= limit;
      };
    const bool pose_ready = pose && pose->header.frame_id == "map" &&
      pose->child_frame_id == "base_link" && ns(pose->header.stamp) > pose_after &&
      fresh(pose->header.stamp, 1000);
    bool current_tf = false;
    try {
      current_tf = fresh(tf->lookupTransform("map", "base_link", tf2::TimePointZero).header.stamp,
        500);
    } catch (const tf2::TransformException &) {
      // The chain may be absent before the first registered observation.
    }
    unsigned matching{};
    bool newest_fresh{};
    std::int64_t last_matching{};
    for (const auto & stamp : samples) {
      if (ns(stamp) > pose_after && ns(stamp) > last_matching && fresh(stamp, 2000) &&
        tf->canTransform("map", "base_link", rclcpp::Time(stamp)) &&
        tf->canTransform("map", "lidar_link", rclcpp::Time(stamp)))
      {
        last_matching = ns(stamp);
        newest_fresh |= fresh(stamp, 1300);
        ++matching;
      }
    }
    output.tf_ready = current_tf;
    // New localization needs two post-request scans. During tracking, one registered scan
    // within the bounded window still proves registration while the pose and TF stay fresh.
    const bool registered = initializing ? newest_fresh && matching >= 2 : matching > 0;
    output.localization_ready = pose_ready && current_tf && registered;
    if (output.localization_ready) {
      output.localization_method = live ? "MAPLESS" : "SLAM";
    }
    output.costmap_ready = fresh(local_cost, 3000) && fresh(global_cost, 3500) &&
      ns(global_cost) > map_after && ns(local_cost) > pose_after;
    output.navigation_ready = output.localization_ready && output.costmap_ready;
    return output;
  }

  bool live_session_locked() const
  {
    if (binding.kind != Binding::LOCALIZATION_SESSION) {
      return false;
    }
    if (managed_session) {
      return true;
    }
    if (!session_ready || !session_ready->localization_ready)
    {
      return false;
    }
    const auto age = age_ms(session_ready->stamp);
    return age && *age <= 1000;
  }

  bool grid_scope_locked() const
  {
    return binding.kind == Binding::SAVED_MAP || live_session_locked();
  }

  bool usable_grid_locked() const
  {
    return grid_scope_locked() && grid && std::ranges::any_of(grid->data, [](auto cell) {
      return cell >= 0;
    });
  }

  void run(std::stop_token stop, const msg::MapJob & work)
  {
    const bool mode_job = work.type == "localization_mode";
    const std::string type = mode_job && work.requested_mode == "saved_map" ? "map_load" : work.type;
    auto outcome = std::string("SUCCEEDED");
    std::string error;
    {
      std::lock_guard lock(mutex);
      status.status = "RUNNING";
      status.stage = "WAITING_FOR_STANDSTILL";
    }
    try {
      wait(stop, 10s, [this] {
          std::lock_guard lock(mutex);
          return safely_stopped_locked();
        }, "STOP_UNCONFIRMED");

      if (type == "localization_mode") {
        change_session(stop, work);
      } else if (type == "initial_pose") {
        stage(stop, "PUBLISHING_INITIAL_POSE");
        wait(stop, 5s, [this] {return initial->get_subscription_count() != 0;},
          "INITIAL_POSE_SUBSCRIBER_UNAVAILABLE");
        configure(stop, "  active: false\n  mapping_enabled: false\n");
        geometry_msgs::msg::PoseWithCovarianceStamped pose;
        pose.header.stamp = ros.now();
        pose.header.frame_id = "map";
        pose.pose.pose.position.x = work.pose.x_m;
        pose.pose.pose.position.y = work.pose.y_m;
        const auto heading = work.pose.yaw_rad;
        pose.pose.pose.orientation.z = std::sin(heading / 2);
        pose.pose.pose.orientation.w = std::cos(heading / 2);
        auto & covariance = pose.pose.covariance;
        covariance[0] = covariance[7] = .25;
        covariance[14] = .04;
        covariance[21] = covariance[28] = .01;
        covariance[35] = .12;
        {
          std::lock_guard lock(mutex);
          check_job_locked(stop);
          pose_after = ns(pose.header.stamp);
          samples.clear();
          initial->publish(pose);
        }
        // Let the Bridge enqueue the Topic callback before resuming scan processing.
        std::this_thread::sleep_for(150ms);
        configure(stop, "  active: true\n");
        {
          std::lock_guard lock(mutex);
          check_job_locked(stop);
          localized = true;
        }
        stage(stop, "WAITING_FOR_LOCALIZATION");
        wait(stop, 30s, [this] {
            std::lock_guard lock(mutex);
            return readiness_locked(true).localization_ready;
          }, "LOCALIZATION_UNCONFIRMED");
      } else {
        bool restore = false;
        if (type == "map_save") {
          std::lock_guard lock(mutex);
          if (!usable_grid_locked()) {
            throw std::runtime_error("GRID_UNCONFIRMED");
          }
          restore = localized || live_session_locked();
        }
        stage(stop, type == "map_load" ? "LOADING_PAIR" : "SAVING_PAIR");
        configure(stop, "  active: false\n");
        const auto started = ros.now().nanoseconds();
        auto value = std::make_shared<Version::Request>();
        value->map_id = work.map_id;
        value->version = work.version;
        if (type == "map_load") {
          configure(stop, "  mapping_enabled: false\n  generate_simplemap: false\n");
          const auto loaded = request_response(mutex, *load, value, stop);
          if (!loaded->success) {
            throw std::runtime_error("MAP_LOAD_FAILED");
          }
          stage(stop, "WAITING_FOR_GRID");
          const auto activation_stamp = loaded->map_load_stamp_ns;
          wait(stop, 7s, [this, started, activation_stamp] {
              std::lock_guard lock(mutex);
              return grid && activation_stamp >= started && ns(grid->info.map_load_time) == activation_stamp;
            }, "GRID_UNCONFIRMED");
          std::lock_guard lock(mutex);
          check_job_locked(stop);
          binding.kind = Binding::SAVED_MAP;
          binding.map_id = value->map_id;
          binding.version = value->version;
          map_digest = loaded->map_digest;
          map_digest_revoked = grid && ns(grid->info.map_load_time) != activation_stamp;
          map_after = activation_stamp;
          status.binding = binding;
        } else {
          bool saved = false;
          try {
            saved = request(mutex, *save, value, stop);
          } catch (...) {
            if (restore && !stop.stop_requested()) {
              configure(stop, "  active: true\n");
            }
            throw;
          }
          if (restore) {
            configure(stop, "  active: true\n");
          }
          if (!saved) {
            throw std::runtime_error("MAP_SAVE_FAILED");
          }
        }
      }
    } catch (const std::exception & exception) {
      outcome = "FAILED";
      error = exception.what();
      if (mode_job) {
        RCLCPP_WARN(ros.get_logger(), "Localization mode job %s failed at %s: %s",
          work.requested_mode.c_str(), status.stage.c_str(), error.c_str());
      }
      if (mode_job && !stop.stop_requested()) {
        try {
          configure(stop, "  active: false\n  mapping_enabled: false\n  generate_simplemap: false\n");
        } catch (const std::exception &) {
          // The readiness and active binding are still cleared below.
        }
      }
    }
    std::lock_guard lock(mutex);
    // A restored business group is a new session. Never mutate its binding or mode.
    if (stop.stop_requested() || !business_available) {
      status.binding = Binding{};
      status.status = "FAILED";
      status.error_code = mode_job ? "MAP_MODE_FAILED" : "INTERRUPTED";
      running = false;
      return;
    }
    if (outcome == "FAILED" && type != "map_save") {
      localized = false;
      if (mode_job) {
        binding = Binding{};
        binding.coordinate_epoch = static_cast<std::uint64_t>(ros.now().nanoseconds());
        status.binding = binding;
        active_mode.clear();
        grid.reset();
        error = error.find("TIMEOUT") == std::string::npos ? "MAP_MODE_FAILED" : "MAP_MODE_TIMEOUT";
      }
    }
    status.status = outcome;
    if (outcome == "SUCCEEDED") {
      status.stage = type == "map_load" ? "AWAITING_INITIAL_POSE" : "COMPLETE";
      if (mode_job) {
        active_mode = work.requested_mode;
      } else if (type == "map_load") {
        active_mode = "saved_map";
      }
    }
    status.error_code = std::move(error);
    running = false;
  }

  rclcpp::Node & ros;
  const fs::path root;
  const bool mode_control;
  mutable std::mutex mutex;
  bool running{}, localized{}, session_closed{}, managed_session{};
  bool business_available{true};
  std::string active_mode;
  std::string map_digest;
  bool map_digest_revoked{};
  Binding binding;
  msg::Readiness::ConstSharedPtr session_ready;
  Grid::ConstSharedPtr grid;
  std::deque<Time> samples;
  Time local_cost, global_cost;
  std::int64_t map_after{}, pose_after{}, live_grid_after{};
  msg::MapJob status;
  Odom::ConstSharedPtr pose;
  Drive::ConstSharedPtr drive;
  Arbiter::ConstSharedPtr arbiter;
  rclcpp::Subscription<Odom>::SharedPtr pose_sub;
  rclcpp::Publisher<msg::Readiness>::SharedPtr ready_pub;
  rclcpp::Publisher<msg::MapView>::SharedPtr view_pub;
  std::shared_ptr<tf2_ros::Buffer> tf;
  std::unique_ptr<tf2_ros::TransformListener> listener;
  rclcpp::Subscription<msg::Readiness>::SharedPtr session;
  rclcpp::Subscription<Grid>::SharedPtr map;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr scans;
  std::vector<rclcpp::Subscription<Grid>::SharedPtr> maps;
  std::vector<rclcpp::Subscription<map_msgs::msg::OccupancyGridUpdate>::SharedPtr> updates;
  rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr initial;
  rclcpp::Client<Version>::SharedPtr save, load;
  rclcpp::Client<Mode>::SharedPtr mode;
  rclcpp::Client<ModeGet>::SharedPtr mode_get;
  rclcpp::Client<Trigger>::SharedPtr new_grid, pause_grid;
  std::jthread worker;
};

MapCoordinator::MapCoordinator(rclcpp::Node & node) : impl_(std::make_unique<Impl>(node)) {}
MapCoordinator::~MapCoordinator() = default;

void MapCoordinator::observe_arbiter(Arbiter::ConstSharedPtr value)
{
  std::lock_guard lock(impl_->mutex);
  impl_->arbiter = std::move(value);
}

void MapCoordinator::observe_drive(Drive::ConstSharedPtr value)
{
  std::lock_guard lock(impl_->mutex);
  impl_->drive = std::move(value);
}

bool MapCoordinator::busy() const
{
  std::lock_guard lock(impl_->mutex);
  return impl_->running;
}

bool MapCoordinator::knows(const std::string & id) const
{
  std::lock_guard lock(impl_->mutex);
  return !id.empty() && impl_->status.job_id == id;
}

std::string MapCoordinator::confirm_program_stop(const std::string & disposition) const
{
  std::lock_guard lock(impl_->mutex);
  if (impl_->running) {
    return "MAP_JOB_BUSY";
  }
  if (impl_->active_mode != "mapping" || disposition == "discard") {
    return {};
  }
  if (disposition == "saved" && impl_->status.type == "map_save" &&
    impl_->status.status == "SUCCEEDED")
  {
    return {};
  }
  return "PROGRAM_MAP_CONFIRMATION_REQUIRED";
}

void MapCoordinator::set_business_available(bool available)
{
  std::lock_guard lock(impl_->mutex);
  if (impl_->business_available == available) {
    return;
  }
  if (!available && impl_->running) {
    // The worker checks this token even if services recover before a late reply.
    impl_->worker.request_stop();
  }
  impl_->business_available = available;
  impl_->localized = false;
  impl_->session_closed = true;
  impl_->session_ready.reset();
  impl_->active_mode = "disabled";
  impl_->map_digest.clear();
  impl_->map_digest_revoked = false;
  const auto epoch = impl_->binding.coordinate_epoch + 1;
  impl_->binding = Binding{};
  impl_->binding.coordinate_epoch = epoch;
  impl_->map_after = impl_->pose_after = impl_->ros.now().nanoseconds();
  impl_->grid.reset();
  impl_->pose.reset();
  impl_->samples.clear();
  impl_->local_cost = impl_->global_cost = Time{};
}

std::string MapCoordinator::begin(const msg::MapJob & job)
{
  std::uint64_t admitted_epoch{};
  const bool mode_job = job.type == "localization_mode";
  const bool load_job = job.type == "map_load" || (mode_job && job.requested_mode == "saved_map");
  {
    std::lock_guard lock(impl_->mutex);
    if (!impl_->business_available) {
      return "NOT_READY";
    }
    if (impl_->running) {
      return "TASK_BUSY";
    }
    admitted_epoch = impl_->binding.coordinate_epoch;
    if (job.job_id.size() != 36) {
      return "INVALID_ARGUMENT";
    }
    if (mode_job) {
      if (!impl_->mode_control) {
        return "FEATURE_DISABLED";
      }
      if (!impl_->mode_services_ready()) {
        return "NOT_READY";
      }
      if (job.requested_mode != "mapping" && job.requested_mode != "localization_session" &&
        job.requested_mode != "saved_map" && job.requested_mode != "disabled")
      {
        return "INVALID_ARGUMENT";
      }
      if (!load_job && (!job.map_id.empty() || !job.version.empty())) {
        return "INVALID_ARGUMENT";
      }
    }
    if (job.type == "initial_pose") {
      if (impl_->binding.kind != Binding::SAVED_MAP || impl_->binding != job.binding) {
        return "MAP_BINDING_MISMATCH";
      }
      if (!std::isfinite(job.pose.x_m) || !std::isfinite(job.pose.y_m) ||
        !std::isfinite(job.pose.yaw_rad) || job.pose.yaw_rad < -std::numbers::pi ||
        job.pose.yaw_rad >= std::numbers::pi)
      {
        return "INVALID_ARGUMENT";
      }
    } else if (!mode_job || load_job) {
      if ((!load_job && job.type != "map_save") ||
        !map_part(job.map_id) || !map_part(job.version))
      {
        return "INVALID_ARGUMENT";
      }
      const auto folder = impl_->root / job.map_id;
      const bool exists = !fs::is_symlink(folder) && bundle(folder / job.version);
      if (load_job && !exists) {
        return "NOT_FOUND";
      }
      if (job.type == "map_save" && exists) {
        return "MAP_VERSION_EXISTS";
      }
      if (job.type == "map_save" && !impl_->usable_grid_locked()) {
        return "NOT_READY";
      }
    }
  }
  if (impl_->worker.joinable()) {
    impl_->worker.join();
  }
  {
    std::lock_guard lock(impl_->mutex);
    if (!impl_->business_available || admitted_epoch != impl_->binding.coordinate_epoch) {
      return "NOT_READY";
    }
    if (job.type != "map_save") {
      impl_->localized = false;
      ++impl_->binding.coordinate_epoch;
      if (load_job || mode_job) {
        impl_->map_digest.clear();
        impl_->map_digest_revoked = false;
        impl_->session_closed = true;
        impl_->managed_session = mode_job;
        impl_->session_ready.reset();
        impl_->binding.kind = 0;
        impl_->binding.map_id.clear();
        impl_->binding.version.clear();
        impl_->binding.localization_session_id.clear();
        impl_->grid.reset();
        impl_->samples.clear();
        impl_->active_mode.clear();
      }
    }
    impl_->status = job;
    impl_->status.status = "ACCEPTED";
    impl_->status.stage = "QUEUED";
    impl_->status.error_code.clear();
    impl_->worker = std::jthread([this, job](std::stop_token stop) {impl_->run(stop, job);});
    impl_->running = true;
  }
  return {};
}

msg::Readiness MapCoordinator::publish()
{
  std::lock_guard lock(impl_->mutex);
  auto ready = impl_->readiness_locked(false);
  if (!impl_->business_available) {
    const auto epoch = ready.binding.coordinate_epoch;
    ready.binding = Binding{};
    ready.binding.coordinate_epoch = epoch;
    ready.localization_ready = ready.navigation_ready = ready.costmap_ready = false;
  }
  ready.stamp = impl_->ros.now();
  msg::MapView view;
  view.stamp = ready.stamp;
  view.binding = impl_->business_available ? impl_->binding : ready.binding;
  if (!impl_->running && view.binding.kind == Binding::SAVED_MAP) {
    view.map_digest_revoked = impl_->map_digest_revoked;
    if (!view.map_digest_revoked && impl_->grid &&
      ns(impl_->grid->info.map_load_time) == impl_->map_after)
    {
      view.map_digest = impl_->map_digest;
    }
  }
  view.busy = impl_->running;
  view.mode_control_supported = impl_->business_available && impl_->mode_services_ready();
  view.mode = !impl_->business_available ? "STANDBY" : impl_->running ? "SWITCHING" :
    (impl_->active_mode == "mapping" ? "MAPPING" :
    (impl_->localized || impl_->live_session_locked()) ? "LOCALIZING" : "STANDBY");
  view.preview_available = impl_->business_available && (!impl_->running || impl_->status.type == "map_save") &&
    impl_->usable_grid_locked();
  if (view.preview_available) {
    const auto load_time = ns(impl_->grid->info.map_load_time);
    if (view.binding.kind == Binding::SAVED_MAP) {
      view.preview_available = load_time == impl_->map_after;
    } else if (view.binding.kind == Binding::LOCALIZATION_SESSION) {
      view.preview_available = load_time >= impl_->live_grid_after;
    }
    if (view.preview_available) {view.grid_stamp = impl_->grid->header.stamp;}
  }
  view.job = impl_->status;
  impl_->ready_pub->publish(ready);
  impl_->view_pub->publish(view);
  return ready;
}
}
