#include "aether_vehicle_gateway/maps.hpp"

#include <algorithm>
#include <cmath>
#include <deque>
#include <filesystem>
#include <fcntl.h>
#include <sys/stat.h>
#include <unistd.h>
#include <regex>
#include "aether_vehicle_gateway/store.hpp"

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <openssl/evp.h>
#include <aether_mola_grid/map_bundle.hpp>
#include <aether_task_executor/msg/map_view.hpp>

namespace aether_vehicle_gateway
{
namespace
{
using namespace std::chrono_literals;
using Binding = RosAdapter::Binding;
using Grid = VehicleMaps::Grid;
using Time = builtin_interfaces::msg::Time;
namespace fs = std::filesystem;

std::int64_t stamp_ns(const Time & stamp)
{
  return static_cast<std::int64_t>(stamp.sec) * 1000000000LL + stamp.nanosec;
}

bool valid_grid(const Grid & grid)
{
  const auto & info = grid.info;
  const auto & p = info.origin.position;
  const auto & q = info.origin.orientation;
  const auto norm = q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w;
  return grid.header.frame_id == "map" && info.width && info.height &&
         info.width <= 4096 && info.height <= 4096 && grid.data.size() == info.width * info.height &&
         std::isfinite(info.resolution) && info.resolution > 0 && std::isfinite(p.x) &&
         std::isfinite(p.y) && std::isfinite(p.z) && std::isfinite(norm) && std::abs(norm - 1.) < .01 &&
         std::ranges::any_of(grid.data, [](auto cell) {return cell >= 0;});
}

bool map_part(std::string_view value)
{
  return !value.empty() && value.size() <= 64 && std::ranges::all_of(value, [](unsigned char c) {
      return (c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') ||
             (c >= '0' && c <= '9') || c == '-' || c == '_';
    });
}

// Pin each directory separately. No archive component may redirect a preview read.
struct File
{
  int fd;
  File(int parent, const char * name, int flags = 0)
  : fd(parent < 0 && parent != AT_FDCWD ? -1 :
      ::openat(parent, name, O_RDONLY | O_CLOEXEC | O_NOFOLLOW | O_NONBLOCK | flags)) {}
  File(const File &) = delete;
  File & operator=(const File &) = delete;
  ~File() {if (fd >= 0) {::close(fd);}}
};

std::string small_file(int dir, const char * name, std::size_t limit)
{
  File file(dir, name);
  struct stat s{};
  if (file.fd < 0 || fstat(file.fd, &s) || !S_ISREG(s.st_mode) ||
    s.st_size <= 0 || static_cast<std::size_t>(s.st_size) > limit) {return {};}
  std::string data(s.st_size, '\0');
  for (std::size_t pos = 0; pos < data.size();) {
    const auto n = ::read(file.fd, data.data() + pos, data.size() - pos);
    if (n <= 0) {return {};}
    pos += n;
  }
  return data;
}

struct Archive
{
  File root, folder, dir;
  std::string digest, image_hash;
  Archive(const fs::path & base, const std::string & id, const std::string & version)
  : root(AT_FDCWD, base.c_str(), O_DIRECTORY), folder(root.fd, id.c_str(), O_DIRECTORY),
    dir(folder.fd, version.c_str(), O_DIRECTORY)
  {
    const auto raw = small_file(dir.fd, "manifest.json", 65536);
    auto manifest = Json::parse(raw, nullptr, false);
    if (!manifest.is_object() || manifest["schema"] != 1 || manifest["map_id"] != id ||
      manifest["version"] != version || manifest["frame_id"] != "map" ||
      !manifest["sha256"].is_object()) {return;}
    for (const char * name : {"map.pgm", "map.yaml", "mola.mm", "mola.simplemap"}) {
      auto & hash = manifest["sha256"][name];
      if (!hash.is_string()) {return;}
      const auto & hex = hash.get_ref<const std::string &>();
      if (hex.size() != 64 || hex.find_first_not_of("0123456789abcdef") != std::string::npos) {return;}
      struct stat s{};
      if (fstatat(dir.fd, name, &s, AT_SYMLINK_NOFOLLOW) || !S_ISREG(s.st_mode)) {return;}
    }
    digest = sha256(raw);
    image_hash = manifest["sha256"]["map.pgm"].get<std::string>();
  }
};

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
  using MapView = aether_task_executor::msg::MapView;
  explicit Impl(RosAdapter & node) : ros(node),
    available(node.declare_parameter("enable_map_management", false)),
    transfer(node.declare_parameter("enable_map_bundle_transfer", false)),
    root(node.declare_parameter("map_root", std::string("/workspace/aether/maps/mola_grid")))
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
        if (view && stamp_ns(message->stamp) <= stamp_ns(view->stamp)) {return;}
        if (view && message->binding != view->binding) {
          // An old frame cannot prove a new coordinate epoch, even for the same archive.
          floor = last_verified_stamp;
          confirmed_load.reset();
          ++generation;
        }
        if (!message->preview_available || (view && !fresh_locked())) {
          if (confirmed_load) {++generation;}
          confirmed_load.reset();
        }
        view = std::move(message);
        confirm_locked();
      });
    map = ros.create_subscription<Grid>("/map", rclcpp::QoS(1).reliable().transient_local(),
      [this](Grid::ConstSharedPtr message) {
        if (message->header.frame_id != "map") {return;}
        const bool usable = valid_grid(*message);
        std::lock_guard lock(mutex);
        const auto stamp = stamp_ns(message->header.stamp);
        if (stamp <= 0 || (grid && stamp <= stamp_ns(grid->header.stamp))) {return;}
        if (grid && (usable != grid_valid || message->info.map_load_time != grid->info.map_load_time)) {
          ++generation;
          if (message->info.map_load_time != grid->info.map_load_time) {confirmed_load.reset();}
        }
        grid = std::move(message);
        grid_valid = usable;
        stamps.emplace_back(stamp, stamp_ns(grid->info.map_load_time));
        if (stamps.size() > 32) {stamps.pop_front();}
        confirm_locked();
      });
    begin = ros.create_client<Begin>("/aether_task_executor/begin_map_job");
  }

  bool fresh_locked() const
  {
    const auto age = view ? ros.age_ms(view->stamp) : std::nullopt;
    return age && *age <= 800;
  }

  void confirm_locked()
  {
    if (!view || !view->preview_available || !view->binding.coordinate_epoch ||
      (view->binding.kind != Binding::SAVED_MAP && view->binding.kind != Binding::LOCALIZATION_SESSION) ||
      !grid) {return;}
    const auto proof = stamp_ns(view->grid_stamp);
    if (confirmed_load) {
      last_verified_stamp = std::max(last_verified_stamp, proof);
      return;
    }
    // Initial pose changes the coordinate epoch without asking the frozen grid to republish.
    // Task explicitly re-attests the loaded archive after the successful localization job.
    const bool frozen_pose = view->binding.kind == Binding::SAVED_MAP &&
      view->job.type == "initial_pose" && view->job.status == "SUCCEEDED" &&
      !view->map_digest.empty() && !view->map_digest_revoked && view->grid_stamp == grid->header.stamp;
    if (proof <= floor && !frozen_pose) {return;}
    for (const auto & [stamp, load] : stamps) {
      if (stamp == stamp_ns(view->grid_stamp) && load == stamp_ns(grid->info.map_load_time)) {
        confirmed_load = load;
        last_verified_stamp = std::max(last_verified_stamp, proof);
        floor = 0;
        ++generation;
        return;
      }
    }
  }

  bool preview_matches_locked() const
  {
    return fresh_locked() && view->preview_available && grid_valid && confirmed_load &&
           *confirmed_load == stamp_ns(grid->info.map_load_time) &&
           (*confirmed_load != 0 || view->grid_stamp == grid->header.stamp);
  }

  RosAdapter & ros;
  const bool available;
  const bool transfer;
  const fs::path root;
  mutable std::mutex mutex;
  std::mutex encode_mutex;
  MapView::ConstSharedPtr view;
  Grid::ConstSharedPtr grid, encoded_grid;
  std::deque<std::pair<std::int64_t, std::int64_t>> stamps;
  std::optional<std::int64_t> confirmed_load;
  std::int64_t floor{}, last_verified_stamp{};
  bool grid_valid{};
  std::uint64_t generation{1}, encoded_generation{};
  std::chrono::steady_clock::time_point encoded_at{};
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
  return aether_mola_grid::export_bundle(aether_mola_grid::version_path(impl_->root, map_id, version), "map");
}

bool VehicleMaps::import_version(const std::string & map_id, const std::string & version,
  std::string_view body) const
{
  if (!map_part(map_id) || !map_part(version)) {
    throw std::invalid_argument("Invalid map version");
  }
  return aether_mola_grid::import_bundle(aether_mola_grid::version_path(impl_->root, map_id, version), "map", body);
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
  if (fs::is_symlink(impl_->root) || !fs::is_directory(impl_->root)) {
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
        Json row{{"map_id", name}, {"version", version}};
        Archive archive(impl_->root, name, version);
        if (!archive.digest.empty()) {row["preview_digest"] = archive.digest;}
        result.push_back(std::move(row));
      }
    }
  }
  std::sort(result.begin(), result.end());
  return result;
}

Json VehicleMaps::archived_preview(const std::string & id, const std::string & version) const
{
  if (!map_part(id) || !map_part(version)) {throw std::invalid_argument("Invalid map version");}
  Archive archive(impl_->root, id, version);
  if (archive.digest.empty()) {return nullptr;}
  auto pgm = small_file(archive.dir.fd, "map.pgm", 4096 * 4096 + 64);
  if (pgm.empty() || sha256(pgm) != archive.image_hash) {return nullptr;}
  static const std::regex header("^P5\\n([0-9]{1,4}) ([0-9]{1,4})\\n255\\n");
  std::smatch m;
  if (!std::regex_search(pgm, m, header)) {return nullptr;}
  const int w = std::stoi(m[1]), h = std::stoi(m[2]);
  if (!w || !h || w > 4096 || h > 4096 ||
    pgm.size() != static_cast<std::size_t>(m.length() + w * h)) {return nullptr;}
  auto * pixels = reinterpret_cast<unsigned char *>(pgm.data() + m.length());
  if (!std::all_of(pixels, pixels + w * h, [](unsigned char p) {
      return p == 0 || p == 205 || p == 254;
    })) {return nullptr;}
  // Archive P5 is already north-up. Never decode arbitrary image formats from disk.
  cv::Mat image(h, w, CV_8UC1, pixels);
  std::vector<unsigned char> png;
  for (int scale = (std::max(w, h) + 1023) / 1024; ; scale *= 2) {
    cv::Mat thumb;
    cv::resize(image, thumb, {std::max(1, w / scale), std::max(1, h / scale)}, 0, 0, cv::INTER_NEAREST);
    if (!cv::imencode(".png", thumb, png)) {return nullptr;}
    if (png.size() <= 256 * 1024) {
      return {{"map_id", id}, {"version", version}, {"preview_digest", archive.digest},
        {"encoding", "occupancy_png8"}, {"width_px", thumb.cols}, {"height_px", thumb.rows},
        {"png_base64", base64(png)}};
    }
    if (scale >= std::max(w, h)) {return nullptr;}
  }
}

Json VehicleMaps::preview(std::string_view after_revision, bool rate_limit)
{
  std::lock_guard encode_lock(impl_->encode_mutex);
  Binding scope;
  Grid::ConstSharedPtr input;
  std::uint64_t generation;
  {
    std::lock_guard lock(impl_->mutex);
    if (!impl_->preview_matches_locked()) {
      return nullptr;
    }
    scope = impl_->view->binding;
    input = impl_->grid;
    generation = impl_->generation;
  }
  if (impl_->encoded_generation == generation && impl_->encoded_grid)
  {
    const bool throttled = rate_limit && std::chrono::steady_clock::now() - impl_->encoded_at < 500ms;
    if (throttled || input == impl_->encoded_grid ||
      (input->info == impl_->encoded_grid->info && input->data == impl_->encoded_grid->data))
    {
      if (!throttled) {impl_->encoded_grid = input;}
      std::lock_guard lock(impl_->mutex);
      if (!impl_->preview_matches_locked() || impl_->generation != generation) {return nullptr;}
      if (after_revision == std::to_string(impl_->image_revision)) {return false;}
      return impl_->encoded;
    }
  }
  std::vector<unsigned char> png;
  const int width = input->info.width, height = input->info.height;
  int scale = (std::max(width, height) + 1023) / 1024;
  cv::Mat thumb;
  while (true) {
    thumb.create((height + scale - 1) / scale, (width + scale - 1) / scale, CV_8UC1);
    for (int y = 0; y < thumb.rows; ++y) {
      auto * row = thumb.ptr<unsigned char>(thumb.rows - 1 - y);
      for (int x = 0; x < thumb.cols; ++x) {
        const auto cell = input->data[y * scale * width + x * scale];
        row[x] = cell < 0 ? 205 : cell >= 65 ? 0 : 254;
      }
    }
    if (!cv::imencode(".png", thumb, png)) {return nullptr;}
    if (png.size() <= 256 * 1024) {break;}
    scale *= 2;
  }
  std::lock_guard lock(impl_->mutex);
  if (!impl_->preview_matches_locked() || impl_->generation != generation)
  {
    return nullptr;
  }
  impl_->encoded_grid = input;
  impl_->encoded_generation = generation;
  impl_->encoded_at = std::chrono::steady_clock::now();
  const auto & frame = input->info.origin;
  const auto & q = frame.orientation;
  impl_->encoded = {{"binding", binding_json(scope)}, {"grid_revision", std::to_string(++impl_->image_revision)},
    {"stamp", {{"sec", input->header.stamp.sec}, {"nanosec", input->header.stamp.nanosec}, {"clock", "ros"}}},
    {"width_px", thumb.cols}, {"height_px", thumb.rows}, {"resolution_m", input->info.resolution * scale},
    {"origin", {{"x_m", frame.position.x}, {"y_m", frame.position.y},
      {"yaw_rad", std::atan2(2 * (q.w*q.z + q.x*q.y), 1 - 2 * (q.y*q.y + q.z*q.z))}}},
    {"encoding", "occupancy_png8"}, {"png_base64", base64(png)}};
  return impl_->encoded;
}

std::uint64_t VehicleMaps::preview_generation() const
{
  std::lock_guard lock(impl_->mutex);
  return impl_->preview_matches_locked() ? impl_->generation : 0;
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
