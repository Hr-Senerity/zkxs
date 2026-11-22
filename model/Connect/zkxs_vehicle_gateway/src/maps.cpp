#include "zkxs_vehicle_gateway/maps.hpp"

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <thread>

#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <map_msgs/msg/occupancy_grid_update.hpp>
#include <mola_msgs/srv/mola_runtime_param_set.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <openssl/evp.h>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <zkxs_mola_grid/srv/map_version.hpp>

namespace zkxs_vehicle_gateway
{
namespace
{
using namespace std::chrono_literals;
using Binding = RosAdapter::Binding;
using Grid = VehicleMaps::Grid;
using Version = zkxs_mola_grid::srv::MapVersion;
using Mode = mola_msgs::srv::MolaRuntimeParamSet;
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
bool request(rclcpp::Client<Service> & service,
  std::shared_ptr<typename Service::Request> value, std::stop_token stop)
{
  if (!service.service_is_ready()) {
    throw std::runtime_error("UPSTREAM_UNAVAILABLE");
  }
  auto future = service.async_send_request(value);
  const auto deadline = std::chrono::steady_clock::now() + 35s;
  while (!stop.stop_requested() && rclcpp::ok() && std::chrono::steady_clock::now() < deadline) {
    if (future.wait_for(100ms) == std::future_status::ready) {
      return future.get()->success;
    }
  }
  service.remove_pending_request(future);
  throw std::runtime_error("UPSTREAM_TIMEOUT");
}

bool finished(const RosAdapter::Task & task)
{
  return task.status == task.SUCCEEDED || task.status == task.CANCELED || task.status == task.FAILED;
}

std::string base64(const std::vector<unsigned char> & input)
{
  std::string output((input.size() + 2) / 3 * 4 + 1, '\0');
  const int size = EVP_EncodeBlock(reinterpret_cast<unsigned char *>(output.data()),
    input.data(), static_cast<int>(input.size()));
  output.resize(size);
  return output;
}
}

Json binding_json(const Binding & frame)
{
  if (frame.kind == Binding::SAVED_MAP) {
    return {{"kind", "saved_map"}, {"frame_id", "map"},
      {"map_id", frame.map_id}, {"version", frame.version}};
  }
  if (frame.kind == Binding::LOCALIZATION_SESSION) {
    return {{"kind", "localization_session"}, {"frame_id", "map"},
      {"localization_session_id", frame.localization_session_id}};
  }
  return nullptr;
}

struct VehicleMaps::Impl
{
  explicit Impl(RosAdapter & node) : ros(node),
    available(node.get_parameter("enable_map_management").as_bool()),
    root(node.declare_parameter("map_root", std::string("/workspace/zkxs/maps/mola_grid")))
  {
    if (!available) {
      return;
    }
    if (!root.is_absolute()) {
      throw std::invalid_argument("map_root must be absolute");
    }
    binding.coordinate_epoch = static_cast<std::uint64_t>(ros.now().nanoseconds());
    tf = std::make_shared<tf2_ros::Buffer>(ros.get_clock());
    listener = std::make_unique<tf2_ros::TransformListener>(*tf, ros.shared_from_this(), false);
    session = ros.create_subscription<RosAdapter::Ready>(
      "/localization/session_readiness", rclcpp::QoS(1).reliable(),
      [this](RosAdapter::Ready::ConstSharedPtr message) {
        const auto & scope = message->binding;
        const auto age = ros.age_ms(message->stamp);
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
          if (grid && ns(grid->header.stamp) <= map_after) {
            grid.reset();
          }
        }
        session_ready = std::move(message);
      });
    map = ros.create_subscription<Grid>("/map", rclcpp::QoS(1).reliable().transient_local(),
      [this](Grid::ConstSharedPtr message) {
        std::lock_guard lock(mutex);
        if (message->header.frame_id == "map" &&
          (binding.kind != Binding::LOCALIZATION_SESSION || ns(message->header.stamp) > map_after))
        {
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
    initial = ros.create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>(
      "/initialpose", rclcpp::QoS(1).reliable());
    save = ros.create_client<Version>("/zkxs_mola_grid/save_map");
    load = ros.create_client<Version>("/zkxs_mola_grid/load_map");
    mode = ros.create_client<Mode>("/mola_runtime_param_set");
  }

  ~Impl()
  {
    worker.request_stop();
    if (worker.joinable()) {
      worker.join();
    }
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
    if (!request(*mode, value, stop)) {
      throw std::runtime_error("MOLA_MODE_REFUSED");
    }
  }

  void stage(std::string_view value)
  {
    std::lock_guard lock(mutex);
    status["stage"] = std::string(value);
  }

  RosAdapter::Ready readiness_locked(const RosAdapter::State & state, bool initializing)
  {
    RosAdapter::Ready output;
    output.binding = binding;
    const bool live = live_session_locked();
    if ((!live && (binding.kind != Binding::SAVED_MAP || !localized)) || !grid ||
      (running && !initializing))
    {
      return output;
    }
    const auto fresh = [this](const Time & t, std::int64_t limit) {
        auto age = ros.age_ms(t);
        return age && *age <= limit;
      };
    const bool pose = state.pose && state.pose->header.frame_id == "map" &&
      state.pose->child_frame_id == "base_link" && ns(state.pose->header.stamp) > pose_after &&
      fresh(state.pose->header.stamp, 1000);
    unsigned matching{};
    bool newest_fresh{};
    std::int64_t last_matching{};
    for (const auto & stamp : samples) {
      if (ns(stamp) > pose_after && ns(stamp) > last_matching && fresh(stamp, 2000) &&
        tf->canTransform("map", "base_link", rclcpp::Time(stamp)) &&
        tf->canTransform("map", "rslidar", rclcpp::Time(stamp)))
      {
        last_matching = ns(stamp);
        newest_fresh |= fresh(stamp, 1300);
        ++matching;
      }
    }
    output.tf_ready = newest_fresh && matching >= 2;
    output.localization_ready = pose && output.tf_ready;
    output.costmap_ready = fresh(local_cost, 3000) && fresh(global_cost, 3500) &&
      ns(global_cost) > map_after && ns(local_cost) > pose_after;
    output.navigation_ready = output.localization_ready && output.costmap_ready;
    return output;
  }

  bool live_session_locked() const
  {
    if (binding.kind != Binding::LOCALIZATION_SESSION || !session_ready ||
      !session_ready->localization_ready)
    {
      return false;
    }
    const auto age = ros.age_ms(session_ready->stamp);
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

  void run(std::stop_token stop, const Json & work)
  {
    const auto type = work.at("type").get<std::string>();
    auto outcome = std::string("SUCCEEDED");
    std::string error;
    {
      std::lock_guard lock(mutex);
      status["status"] = "RUNNING";
      status["stage"] = "WAITING_FOR_STANDSTILL";
    }
    try {
      wait(stop, 10s, [this] {
          const auto state = ros.sample();
          if (!state.drive || !state.arbiter || !state.drive->healthy ||
            state.drive->emergency_stop || state.arbiter->estop_latched ||
            !state.arbiter->standstill_confirmed || !state.drive->standstill ||
            state.arbiter->state != RosAdapter::Arbiter::LOCKED)
          {
            return false;
          }
          const auto drive_age = ros.age_ms(state.drive->stamp);
          const auto arb_age = ros.age_ms(state.arbiter->stamp);
          return drive_age && *drive_age < 250 && arb_age && *arb_age < 250 &&
                 (!state.task || finished(state.task->task));
        }, "STOP_UNCONFIRMED");

      if (type == "initial_pose") {
        stage("PUBLISHING_INITIAL_POSE");
        wait(stop, 5s, [this] {return initial->get_subscription_count() != 0;},
          "INITIAL_POSE_SUBSCRIBER_UNAVAILABLE");
        configure(stop, "  active: false\n  mapping_enabled: false\n");
        geometry_msgs::msg::PoseWithCovarianceStamped pose;
        pose.header.stamp = ros.now();
        pose.header.frame_id = "map";
        pose.pose.pose.position.x = work.at("pose").at("x_m").get<double>();
        pose.pose.pose.position.y = work.at("pose").at("y_m").get<double>();
        const auto heading = work.at("pose").at("yaw_rad").get<double>();
        pose.pose.pose.orientation.z = std::sin(heading / 2);
        pose.pose.pose.orientation.w = std::cos(heading / 2);
        auto & covariance = pose.pose.covariance;
        covariance[0] = covariance[7] = .25;
        covariance[14] = .04;
        covariance[21] = covariance[28] = .01;
        covariance[35] = .12;
        {
          std::lock_guard lock(mutex);
          pose_after = ns(pose.header.stamp);
          samples.clear();
        }
        initial->publish(pose);
        // Let the Bridge enqueue the Topic callback before resuming scan processing.
        std::this_thread::sleep_for(150ms);
        configure(stop, "  active: true\n");
        {
          std::lock_guard lock(mutex);
          localized = true;
        }
        stage("WAITING_FOR_LOCALIZATION");
        wait(stop, 30s, [this] {
            auto state = ros.sample();
            std::lock_guard lock(mutex);
            return readiness_locked(state, true).localization_ready;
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
        stage(type == "map_load" ? "LOADING_PAIR" : "SAVING_PAIR");
        configure(stop, "  active: false\n");
        const auto started = ros.now().nanoseconds();
        auto value = std::make_shared<Version::Request>();
        value->map_id = work.at("map_id").get<std::string>();
        value->version = work.at("version").get<std::string>();
        if (type == "map_load") {
          configure(stop, "  mapping_enabled: false\n");
          if (!request(*load, value, stop)) {
            throw std::runtime_error("MAP_LOAD_FAILED");
          }
          stage("WAITING_FOR_GRID");
          wait(stop, 7s, [this, started] {
              std::lock_guard lock(mutex);
              return grid && ns(grid->info.map_load_time) >= started;
            }, "GRID_UNCONFIRMED");
          std::lock_guard lock(mutex);
          binding.kind = Binding::SAVED_MAP;
          binding.map_id = value->map_id;
          binding.version = value->version;
          map_after = ns(grid->info.map_load_time);
          status["binding"] = binding_json(binding);
        } else {
          bool saved = false;
          try {
            saved = request(*save, value, stop);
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
    }
    std::lock_guard lock(mutex);
    if (outcome == "FAILED" && type != "map_save") {
      localized = false;
    }
    status["status"] = outcome;
    status["stage"] = outcome == "SUCCEEDED" ?
      (type == "map_load" ? "AWAITING_INITIAL_POSE" : "COMPLETE") : status["stage"].get<std::string>();
    status["error"] = error.empty() ? Json(nullptr) :
      Json{{"code", error}, {"message", error}, {"retryable", false}};
    running = false;
  }

  RosAdapter & ros;
  const bool available;
  const fs::path root;
  mutable std::mutex mutex, encode_mutex;
  bool running{}, localized{}, session_closed{};
  Binding binding;
  RosAdapter::Ready::ConstSharedPtr session_ready;
  Grid::ConstSharedPtr grid;
  std::deque<Time> samples;
  Time local_cost, global_cost;
  std::int64_t map_after{}, pose_after{};
  Json status;
  std::uint64_t image_revision{};
  Grid::ConstSharedPtr encoded_grid;
  Binding encoded_scope;
  Json encoded;
  std::shared_ptr<tf2_ros::Buffer> tf;
  std::unique_ptr<tf2_ros::TransformListener> listener;
  rclcpp::Subscription<RosAdapter::Ready>::SharedPtr session;
  rclcpp::Subscription<Grid>::SharedPtr map;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr scans;
  std::vector<rclcpp::Subscription<Grid>::SharedPtr> maps;
  std::vector<rclcpp::Subscription<map_msgs::msg::OccupancyGridUpdate>::SharedPtr> updates;
  rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr initial;
  rclcpp::Client<Version>::SharedPtr save, load;
  rclcpp::Client<Mode>::SharedPtr mode;
  std::jthread worker;
};

VehicleMaps::VehicleMaps(RosAdapter & ros) : impl_(std::make_unique<Impl>(ros)) {}
VehicleMaps::~VehicleMaps() = default;
bool VehicleMaps::enabled() const {return impl_->available;}
bool VehicleMaps::busy() const {std::lock_guard lock(impl_->mutex); return impl_->running;}

std::string VehicleMaps::mode() const
{
  std::lock_guard lock(impl_->mutex);
  return impl_->running ? "SWITCHING" :
         (impl_->localized || impl_->live_session_locked()) ? "LOCALIZING" : "STANDBY";
}

RosAdapter::Ready VehicleMaps::readiness()
{
  auto state = impl_->ros.sample();
  std::lock_guard lock(impl_->mutex);
  return impl_->readiness_locked(state, false);
}

Json VehicleMaps::list() const
{
  Json result = Json::array();
  if (!fs::is_directory(impl_->root)) {
    return result;
  }
  for (const auto & folder : fs::directory_iterator(impl_->root)) {
    const auto name = folder.path().filename().string();
    if (!map_part(name) || !folder.is_directory() || folder.is_symlink()) {
      continue;
    }
    for (const auto & entry : fs::directory_iterator(folder.path())) {
      const auto version = entry.path().filename().string();
      if (map_part(version) && bundle(entry.path())) {
        result.push_back({{"map_id", name}, {"version", version}});
      }
    }
  }
  std::sort(result.begin(), result.end());
  return result;
}

Grid::ConstSharedPtr VehicleMaps::grid() const
{
  std::lock_guard lock(impl_->mutex);
  return impl_->usable_grid_locked() ? impl_->grid : nullptr;
}

Json VehicleMaps::preview()
{
  Binding scope;
  Grid::ConstSharedPtr input;
  {
    std::lock_guard lock(impl_->mutex);
    if ((impl_->running && impl_->status.value("type", "") != "map_save") ||
      !impl_->grid_scope_locked())
    {
      return nullptr;
    }
    scope = impl_->binding;
    input = impl_->grid;
  }
  if (!input || !input->info.width || !input->info.height || input->info.width > 4096 ||
    input->info.height > 4096 || input->data.size() != input->info.width * input->info.height ||
    std::ranges::all_of(input->data, [](auto x) {return x < 0;}))
  {
    return nullptr;
  }
  std::lock_guard encode_lock(impl_->encode_mutex);
  if (impl_->encoded_grid && impl_->encoded_scope == scope &&
    input->info == impl_->encoded_grid->info && input->data == impl_->encoded_grid->data)
  {
    return impl_->encoded;
  }
  cv::Mat image(input->info.height, input->info.width, CV_8UC1);
  for (unsigned y = 0; y < input->info.height; ++y) {
    for (unsigned x = 0; x < input->info.width; ++x) {
      const auto cell = input->data[y * input->info.width + x];
      image.at<unsigned char>(input->info.height - 1 - y, x) = cell < 0 ? 205 : cell >= 65 ? 0 : 254;
    }
  }
  std::vector<unsigned char> png;
  double scale = 1.;
  if (std::max(image.cols, image.rows) > 1024) {
    scale = std::ceil(std::max(image.cols, image.rows) / 1024.);
    cv::resize(image, image, {}, 1. / scale, 1. / scale, cv::INTER_NEAREST);
  }
  if (!cv::imencode(".png", image, png) || png.size() > 256 * 1024) {
    return nullptr;
  }
  std::lock_guard lock(impl_->mutex);
  if (impl_->binding != scope || !impl_->grid_scope_locked() ||
    (impl_->running && impl_->status.value("type", "") != "map_save"))
  {
    return nullptr;
  }
  impl_->encoded_grid = input;
  impl_->encoded_scope = scope;
  const auto & frame = input->info.origin;
  const auto & q = frame.orientation;
  impl_->encoded = {{"binding", binding_json(scope)}, {"grid_revision", std::to_string(++impl_->image_revision)},
    {"stamp", {{"sec", input->header.stamp.sec}, {"nanosec", input->header.stamp.nanosec}, {"clock", "ros"}}},
    {"width_px", image.cols}, {"height_px", image.rows}, {"resolution_m", input->info.resolution * scale},
    {"origin", {{"x_m", frame.position.x}, {"y_m", frame.position.y},
      {"yaw_rad", std::atan2(2 * (q.w*q.z + q.x*q.y), 1 - 2 * (q.y*q.y + q.z*q.z))}}},
    {"encoding", "occupancy_png8"}, {"png_base64", base64(png)}};
  return impl_->encoded;
}

void VehicleMaps::start(Json job)
{
  {
    std::lock_guard lock(impl_->mutex);
    if (impl_->running) {
      throw std::logic_error("A map job is already running");
    }
  }
  if (impl_->worker.joinable()) {
    impl_->worker.join();
  }
  {
    std::lock_guard lock(impl_->mutex);
    const auto type = job.at("type").get<std::string>();
    if (type != "map_save") {
      impl_->localized = false;
      ++impl_->binding.coordinate_epoch;
      if (type == "map_load") {
        impl_->session_closed = true;
        impl_->binding.kind = 0;
        impl_->binding.localization_session_id.clear();
      }
    }
    impl_->status = job;
    impl_->running = true;
  }
  impl_->worker = std::jthread([this, job = std::move(job)](std::stop_token stop) {
      impl_->run(stop, job);
    });
}

Json VehicleMaps::job() const
{
  std::lock_guard lock(impl_->mutex);
  return impl_->status;
}
}
