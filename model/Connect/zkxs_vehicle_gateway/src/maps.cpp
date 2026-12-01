#include "zkxs_vehicle_gateway/maps.hpp"

#include <algorithm>
#include <cmath>
#include <filesystem>

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <openssl/evp.h>
#include <zkxs_mola_grid/map_bundle.hpp>
#include <zkxs_task_executor/msg/map_view.hpp>

namespace zkxs_vehicle_gateway
{
namespace
{
using namespace std::chrono_literals;
using Binding = RosAdapter::Binding;
using Grid = VehicleMaps::Grid;
using Time = builtin_interfaces::msg::Time;
namespace fs = std::filesystem;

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
      {"map_id", frame.map_id}, {"version", frame.version}, {"coordinate_epoch", std::to_string(frame.coordinate_epoch)}};
  }
  if (frame.kind == Binding::LOCALIZATION_SESSION) {
    return {{"kind", "localization_session"}, {"frame_id", "map"},
      {"localization_session_id", frame.localization_session_id}, {"coordinate_epoch", std::to_string(frame.coordinate_epoch)}};
  }
  return nullptr;
}

struct VehicleMaps::Impl
{
  using MapView = zkxs_task_executor::msg::MapView;
  explicit Impl(RosAdapter & node) : ros(node),
    available(node.declare_parameter("enable_map_management", false)),
    transfer(node.declare_parameter("enable_map_bundle_transfer", false)),
    root(node.declare_parameter("map_root", std::string("/workspace/zkxs/maps/mola_grid")))
  {
    if ((available || transfer) && !root.is_absolute()) {
      throw std::invalid_argument("map_root must be absolute");
    }
    if (!available) {
      return;
    }
    scoped = ros.create_subscription<MapView>("/task_executor/map_view",
      rclcpp::QoS(1).reliable().transient_local(), [this](MapView::ConstSharedPtr message) {
        std::lock_guard lock(mutex);
        view = std::move(message);
      });
    map = ros.create_subscription<Grid>("/map", rclcpp::QoS(1).reliable().transient_local(),
      [this](Grid::ConstSharedPtr message) {
        std::lock_guard lock(mutex);
        if (message->header.frame_id == "map") {
          grid = std::move(message);
        }
      });
    begin = ros.create_client<Begin>("/zkxs_task_executor/begin_map_job");
  }

  bool fresh_locked() const
  {
    const auto age = view ? ros.age_ms(view->stamp) : std::nullopt;
    return age && *age <= 800;
  }

  bool preview_matches_locked() const
  {
    return fresh_locked() && view->preview_available && grid &&
           grid->header.stamp == view->grid_stamp;
  }

  RosAdapter & ros;
  const bool available;
  const bool transfer;
  const fs::path root;
  mutable std::mutex mutex;
  std::mutex encode_mutex;
  MapView::ConstSharedPtr view;
  Grid::ConstSharedPtr grid, encoded_grid;
  Binding encoded_scope;
  Json encoded;
  std::uint64_t image_revision{};
  rclcpp::Subscription<MapView>::SharedPtr scoped;
  rclcpp::Subscription<Grid>::SharedPtr map;
  rclcpp::Client<Begin>::SharedPtr begin;
};

VehicleMaps::VehicleMaps(RosAdapter & ros) : impl_(std::make_unique<Impl>(ros)) {}
VehicleMaps::~VehicleMaps() = default;
bool VehicleMaps::enabled() const {return impl_->available;}
bool VehicleMaps::transfer_enabled() const {return impl_->transfer;}

bool VehicleMaps::mode_control() const
{
  std::lock_guard lock(impl_->mutex);
  return impl_->fresh_locked() && impl_->view->mode_control_supported;
}

std::string VehicleMaps::export_version(const std::string & map_id, const std::string & version) const
{
  if (!map_part(map_id) || !map_part(version)) {
    throw std::invalid_argument("Invalid map version");
  }
  return zkxs_mola_grid::export_bundle(zkxs_mola_grid::version_path(impl_->root, map_id, version), "map");
}

bool VehicleMaps::import_version(const std::string & map_id, const std::string & version,
  std::string_view body) const
{
  if (!map_part(map_id) || !map_part(version)) {
    throw std::invalid_argument("Invalid map version");
  }
  return zkxs_mola_grid::import_bundle(zkxs_mola_grid::version_path(impl_->root, map_id, version), "map", body);
}

bool VehicleMaps::ready() const
{
  std::lock_guard lock(impl_->mutex);
  return impl_->begin && impl_->begin->service_is_ready() && impl_->fresh_locked();
}

bool VehicleMaps::busy() const
{
  std::lock_guard lock(impl_->mutex);
  return impl_->fresh_locked() && impl_->view->busy;
}

std::string VehicleMaps::mode() const
{
  return fresh_mode().value_or("STANDBY");
}

std::optional<std::string> VehicleMaps::fresh_mode() const
{
  std::lock_guard lock(impl_->mutex);
  return impl_->fresh_locked() ? std::optional(impl_->view->mode) : std::nullopt;
}

VehicleMaps::ArchiveEvidence VehicleMaps::archive_evidence(const Binding & binding) const
{
  std::lock_guard lock(impl_->mutex);
  if (binding.kind != Binding::SAVED_MAP || !impl_->fresh_locked() ||
    impl_->view->busy || impl_->view->binding != binding)
  {
    return {};
  }
  if (impl_->view->map_digest_revoked) {
    return {{}, true};
  }
  const auto & digest = impl_->view->map_digest;
  if (digest.size() != 64 || digest.find_first_not_of("0123456789abcdef") != std::string::npos) {
    return {};
  }
  return {digest, false};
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

Json VehicleMaps::preview()
{
  Binding scope;
  Grid::ConstSharedPtr input;
  {
    std::lock_guard lock(impl_->mutex);
    if (!impl_->preview_matches_locked()) {
      return nullptr;
    }
    scope = impl_->view->binding;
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
    std::lock_guard lock(impl_->mutex);
    return impl_->preview_matches_locked() && impl_->view->binding == scope ?
           impl_->encoded : Json(nullptr);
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
  if (!impl_->preview_matches_locked() || impl_->view->binding != scope ||
    impl_->grid != input)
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

std::shared_ptr<VehicleMaps::Begin::Response> VehicleMaps::start(const Begin::Request & request)
{
  if (!impl_->begin || !impl_->begin->service_is_ready()) {
    return {};
  }
  auto future = impl_->begin->async_send_request(std::make_shared<Begin::Request>(request));
  if (future.wait_for(1200ms) == std::future_status::ready) {
    return future.get();
  }
  impl_->begin->remove_pending_request(future);
  return {};
}

Json VehicleMaps::job() const
{
  std::lock_guard lock(impl_->mutex);
  if (!impl_->fresh_locked() || impl_->view->job.job_id.empty()) {
    return nullptr;
  }
  const auto & job = impl_->view->job;
  Json value = {{"job_id",job.job_id},{"type",job.type},{"status",job.status},{"stage",job.stage},
    {"error",job.error_code.empty() ? Json(nullptr) : Json{{"code",job.error_code},
      {"message",job.error_code},{"retryable",false}}}};
  if (job.type == "initial_pose") {
    value["pose"] = {{"x_m",job.pose.x_m},{"y_m",job.pose.y_m},{"yaw_rad",job.pose.yaw_rad}};
  } else if (job.type == "localization_mode") {
    value["requested_mode"] = job.requested_mode;
  }
  if (!job.map_id.empty()) {
    value.update({{"map_id",job.map_id},{"version",job.version}});
  }
  if (job.binding.kind != 0) {
    value["binding"] = binding_json(job.binding);
  }
  return value;
}
}
