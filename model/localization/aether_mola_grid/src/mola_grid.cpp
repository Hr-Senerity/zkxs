#include "aether_mola_grid/mola_grid.hpp"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <new>
#include <stdexcept>
#include <tuple>

#include "rcl_interfaces/msg/parameter_descriptor.hpp"
#include "rclcpp/create_timer.hpp"
#include "aether_mola_grid/map_bundle.hpp"

namespace aether_mola_grid
{
namespace fs = std::filesystem;
using Seconds = std::chrono::duration<double>;

MolaGrid::MolaGrid()
: Node("aether_mola_grid"),
  worker_(create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive)),
  operations_(create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive)),
  replies_(create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive)),
  tf_buffer_(get_clock()), tf_listener_(tf_buffer_, this, false)
{
  rcl_interfaces::msg::ParameterDescriptor readonly;
  readonly.read_only = true;
  const auto parameter = [this, &readonly](const char * name, auto value) {
      return declare_parameter(name, value, readonly);
    };
  limits_ = {
    parameter("min_height", 0.05), parameter("max_height", 0.50), parameter("min_range", 0.25),
    parameter("marking_range", 20.0), parameter("clearing_range", 25.0),
    parameter("max_points_per_scan", int64_t{30000}), parameter("max_rays_per_scan", int64_t{2048})};
  limits_.validate();

  map_frame_ = parameter("map_frame", std::string("map"));
  sensor_frame_ = parameter("sensor_frame", std::string("lidar_link"));
  if (map_frame_.empty() || sensor_frame_.empty() || map_frame_ == sensor_frame_) {
    throw std::invalid_argument("map_frame and sensor_frame must be different, non-empty TF frames");
  }
  auto root = parameter("map_root", std::string("/workspace/aether/maps/mola_grid"));
  if (root == "~" || root.starts_with("~/")) {
    const auto * home = std::getenv("HOME");
    if (!home || !*home) {
      throw std::invalid_argument("Unable to expand map_root");
    }
    root.replace(0, 1, home);
  }
  if (!fs::path(root).is_absolute()) {
    throw std::invalid_argument("map_root must be an absolute path shared with MOLA");
  }
  root_ = fs::weakly_canonical(root);
  const auto bounded = [&parameter](const char * name, auto value, double minimum, double maximum) {
      const auto actual = parameter(name, value);
      if (!std::isfinite(actual) || actual < minimum || actual > maximum) {
        throw std::invalid_argument(std::string("Out-of-range parameter: ") + name);
      }
      return actual;
    };
  max_cloud_bytes_ = bounded("max_cloud_bytes", int64_t{33554432}, 12, 67108864);
  const auto publish_hz = bounded("publish_hz", 2.0, 0.1, 20);
  const auto scan_hz = bounded("scan_processing_hz", 20.0, 1, 100);
  tf_wait_s_ = bounded("tf_wait_s", 0.20, 0, 2);
  mola_timeout_s_ = bounded("mola_timeout_s", 30.0, 0.1, 300);

  cells_.assign(geometry_.size(), unknown);
  map_time_ = now();
  publisher_ = create_publisher<Grid>(
    parameter("map_topic", std::string("/map")), rclcpp::QoS(1).reliable().transient_local());
  subscriber_ = create_subscription<Cloud>(
    parameter("scan_topic", std::string("/lidar_odometry/deskewed_scan_points")),
    rclcpp::QoS(1).best_effort(), [this](Cloud::ConstSharedPtr scan) {on_scan(std::move(scan));});
  const auto period = [](double hz) {
      return std::chrono::duration_cast<std::chrono::nanoseconds>(Seconds(1.0 / hz));
    };
  scan_timer_ = rclcpp::create_timer(
    this, get_clock(), period(scan_hz), [this] {process_scan();}, worker_);
  map_timer_ = rclcpp::create_timer(
    this, get_clock(), period(publish_hz), [this] {publish_map();}, worker_);
  save_client_ = create_client<mola_msgs::srv::MapSave>(
    parameter("mola_save_service", std::string("/map_save")), rclcpp::ServicesQoS(), replies_);
  load_client_ = create_client<mola_msgs::srv::MapLoad>(
    parameter("mola_load_service", std::string("/map_load")), rclcpp::ServicesQoS(), replies_);
  save_server_ = create_service<MapVersion>(
    "~/save_map",
    [this](MapVersion::Request::SharedPtr request, MapVersion::Response::SharedPtr response) {
      save_map(*request, *response);
    }, rclcpp::ServicesQoS(), operations_);
  load_server_ = create_service<MapVersion>(
    "~/load_map",
    [this](MapVersion::Request::SharedPtr request, MapVersion::Response::SharedPtr response) {
      load_map(*request, *response);
    }, rclcpp::ServicesQoS(), operations_);
  new_server_ = create_service<Trigger>(
    "~/new_map", [this](Trigger::Request::SharedPtr, Trigger::Response::SharedPtr response) {
      new_map(*response);
    }, rclcpp::ServicesQoS(), operations_);
  pause_server_ = create_service<Trigger>(
    "~/pause_map", [this](Trigger::Request::SharedPtr, Trigger::Response::SharedPtr response) {
      pause_map(*response);
    }, rclcpp::ServicesQoS(), operations_);
  publish_locked();
}

void MolaGrid::on_scan(Cloud::ConstSharedPtr message)
{
  const auto & stamp_msg = message->header.stamp;
  if (stamp_msg.sec < 0 || stamp_msg.nanosec >= 1000000000 ||
    message->header.frame_id.empty() || message->data.size() > max_cloud_bytes_)
  {
    return;
  }
  const auto stamp = rclcpp::Time(stamp_msg).nanoseconds();
  std::lock_guard lock(mutex_);
  if (frozen_ || switching_ || stamp <= std::max(stamp_floor_, last_stamp_) ||
    (pending_scan_ && stamp <= pending_scan_->stamp))
  {
    return;
  }
  pending_scan_ = Scan{std::move(message), stamp,
    Clock::now() + std::chrono::duration_cast<Clock::duration>(Seconds(tf_wait_s_)), epoch_};
}

void MolaGrid::process_scan()
{
  std::optional<Scan> scan;
  std::optional<Geometry> current;
  {
    std::lock_guard lock(mutex_);
    scan = pending_scan_;
    if (seeded_) {
      current = geometry_;
    }
  }
  if (!scan) {
    return;
  }
  const auto forget_scan = [this, &scan] {
      std::lock_guard lock(mutex_);
      if (pending_scan_ && pending_scan_->stamp == scan->stamp && pending_scan_->epoch == scan->epoch) {
        pending_scan_.reset();
      }
    };
  geometry_msgs::msg::Transform sensor;
  std::optional<geometry_msgs::msg::Transform> transform;
  try {
    const rclcpp::Time when(scan->message->header.stamp, get_clock()->get_clock_type());
    sensor = tf_buffer_.lookupTransform(map_frame_, sensor_frame_, when).transform;
    const auto & source = scan->message->header.frame_id;
    if (source != map_frame_) {
      transform = source == sensor_frame_ ? sensor :
        tf_buffer_.lookupTransform(map_frame_, source, when).transform;
    }
  } catch (const tf2::TransformException & error) {
    if (Clock::now() >= scan->expires) {
      forget_scan();
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "Skipped scan without stamped TF: %s",
        error.what());
    }
    return;
  }

  forget_scan();
  Evidence evidence;
  std::optional<Geometry> next;
  try {
    auto points = read_xyz(*scan->message, limits_.max_points);
    if (transform) {
      transform_points(points, *transform);
    }
    const auto & p = sensor.translation;
    const Point origin{p.x, p.y, p.z};
    next = live_geometry(current, limits_, origin, points);
    if (next) {
      evidence = scan_evidence(*next, limits_, origin, points);
    }
  } catch (const std::exception & error) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "Skipped grid scan: %s", error.what());
    return;
  }

  std::lock_guard lock(mutex_);
  if (scan->epoch != epoch_ || frozen_ || switching_) {
    return;
  }
  last_stamp_ = scan->stamp;
  if (pending_scan_ && pending_scan_->stamp <= last_stamp_) {
    pending_scan_.reset();
  }
  if (!next || (evidence.free.empty() && evidence.occupied.empty())) {
    return;
  }
  if (!seeded_ || geometry_ != *next) {
    try {
      auto resized = seeded_ ? retain_cells(geometry_, cells_, *next) : Cells(next->size(), unknown);
      geometry_ = *next;
      cells_ = std::move(resized);
      seeded_ = true;
      dirty_ = true;
    } catch (const std::bad_alloc &) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
        "Unable to expand live grid; preserving previous grid");
      return;
    }
  }
  for (const auto i : evidence.free) {
    dirty_ |= cells_[i] != free_cell;
    cells_[i] = free_cell;
  }
  for (const auto i : evidence.occupied) {
    dirty_ |= cells_[i] != occupied;
    cells_[i] = occupied;
  }
}

void MolaGrid::publish_map()
{
  std::lock_guard lock(mutex_);
  if (dirty_ && !switching_) {
    publish_locked();
  }
}

void MolaGrid::publish_locked()
{
  Grid message;
  message.header.stamp = now();
  message.header.frame_id = map_frame_;
  message.info.map_load_time = map_time_;
  message.info.resolution = geometry_.resolution;
  message.info.width = geometry_.width;
  message.info.height = geometry_.height;
  message.info.origin.position.x = geometry_.origin_x;
  message.info.origin.position.y = geometry_.origin_y;
  message.info.origin.orientation.w = 1;
  message.data = cells_;
  publisher_->publish(message);
  dirty_ = false;
}

void MolaGrid::discard_scans_locked()
{
  ++epoch_;
  pending_scan_.reset();
}

void MolaGrid::replace_grid_locked(Geometry geometry, Cells cells, bool frozen)
{
  discard_scans_locked();
  geometry_ = geometry;
  cells_ = std::move(cells);
  seeded_ = false;
  frozen_ = frozen;
  const auto stamp = now();
  stamp_floor_ = stamp.nanoseconds();
  last_stamp_ = 0;
  map_time_ = stamp;
  publish_locked();
}

void MolaGrid::require_idle_mola()
{
  if (pending_call_) {
    const auto previous = pending_call_;
    std::lock_guard lock(previous->mutex);
    if (!previous->finished) {
      throw std::runtime_error("Previous MOLA request has not finished. Keep navigation paused.");
    }
    pending_call_.reset();
  }
}

template<class Service>
void MolaGrid::call_mola(
  const typename rclcpp::Client<Service>::SharedPtr & client,
  const fs::path & map_path, const fs::path & late_cleanup)
{
  if (!client->service_is_ready()) {
    throw std::runtime_error(std::string("MOLA service is unavailable: ") + client->get_service_name());
  }
  auto request = std::make_shared<typename Service::Request>();
  request->map_path = map_path.string();
  const auto pending = std::make_shared<MolaRequest>();
  client->async_send_request(request,
    [pending, late_cleanup](typename rclcpp::Client<Service>::SharedFuture future) {
      std::lock_guard lock(pending->mutex);
      const auto result = future.get();
      if (!result->success) {
        pending->error = result->error_message.empty() ?
          "MOLA rejected the request" : result->error_message;
      }
      if (pending->timed_out && !late_cleanup.empty()) {
        std::error_code error;
        fs::remove_all(late_cleanup, error);
      }
      pending->finished = true;
      pending->ready.notify_one();
    });
  pending_call_ = pending;
  std::unique_lock lock(pending->mutex);
  if (!pending->ready.wait_for(lock, Seconds(mola_timeout_s_), [&pending] {return pending->finished;})) {
    pending->timed_out = true;
    throw std::runtime_error("MOLA response timed out and may still be running");
  }
  pending_call_.reset();
  if (!pending->error.empty()) {
    throw std::runtime_error(pending->error);
  }
}

void MolaGrid::save_map(const MapVersion::Request & request, MapVersion::Response & response)
{
  fs::path staging;
  try {
    require_idle_mola();
    if (load_unconfirmed_) {
      throw std::runtime_error("MOLA load failed. Recover a paired map before saving.");
    }
    const auto destination = version_path(root_, request.map_id, request.version);
    if (fs::exists(destination)) {
      throw std::runtime_error("This map version already exists");
    }
    Geometry geometry;
    Cells cells;
    {
      std::lock_guard lock(mutex_);
      std::tie(geometry, cells) = archive_grid(geometry_, cells_);
      switching_ = true;
      discard_scans_locked();
    }
    staging = create_staging(destination.parent_path());
    write_grid(staging, geometry, cells);
    call_mola<mola_msgs::srv::MapSave>(save_client_, staging / "mola", staging);
    commit_bundle(staging, destination, map_frame_);
    response.success = true;
  } catch (const std::exception & error) {
    response.error_message = error.what();
  }
  {
    std::lock_guard lock(mutex_);
    switching_ = false;
  }
  if (!staging.empty() && !pending_call_) {
    std::error_code error;
    fs::remove_all(staging, error);
  }
}

void MolaGrid::load_map(const MapVersion::Request & request, MapVersion::Response & response)
{
  bool sent = false;
  try {
    require_idle_mola();
    const auto directory = version_path(root_, request.map_id, request.version);
    std::string digest;
    auto [geometry, cells] = read_bundle(directory, map_frame_, digest);
    if (!load_client_->service_is_ready()) {
      throw std::runtime_error(std::string("MOLA service is unavailable: ") +
              load_client_->get_service_name());
    }
    {
      std::lock_guard lock(mutex_);
      switching_ = true;
      frozen_ = true;
      load_unconfirmed_ = true;
      dirty_ = false;
      discard_scans_locked();
    }
    sent = true;
    call_mola<mola_msgs::srv::MapLoad>(load_client_, directory / "mola");
    {
      std::lock_guard lock(mutex_);
      replace_grid_locked(geometry, std::move(cells), true);
      load_unconfirmed_ = false;
      response.map_load_stamp_ns = rclcpp::Time(map_time_).nanoseconds();
    }
    response.map_digest = std::move(digest);
    response.success = true;
  } catch (const std::exception & error) {
    response.error_message = error.what();
    if (sent) {
      response.error_message += " The previous grid is frozen. Keep navigation paused and recover MOLA.";
    }
  }
  std::lock_guard lock(mutex_);
  switching_ = false;
}

void MolaGrid::new_map(Trigger::Response & response)
{
  try {
    require_idle_mola();
    Cells cells(empty_geometry_.size(), unknown);
    std::lock_guard lock(mutex_);
    replace_grid_locked(empty_geometry_, std::move(cells), false);
    load_unconfirmed_ = false;
    response.success = true;
    response.message = "Empty live grid started. MOLA mode is managed separately.";
  } catch (const std::exception & error) {
    response.message = error.what();
  }
}

void MolaGrid::pause_map(Trigger::Response & response)
{
  try {
    require_idle_mola();
    Cells cells(empty_geometry_.size(), unknown);
    std::lock_guard lock(mutex_);
    replace_grid_locked(empty_geometry_, std::move(cells), true);
    load_unconfirmed_ = false;
    response.success = true;
  } catch (const std::exception & error) {
    response.message = error.what();
  }
}
}
