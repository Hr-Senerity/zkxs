#include "aether_vehicle_gateway/hevc_preview.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <deque>
#include <regex>
#include <utility>

#include <aether_nv12_frame/descriptor.hpp>
#include <aether_nv12_frame/msg/vision_frame_result.hpp>
#include <aether_task_executor/msg/vision_endpoint.hpp>
#include "aether_vehicle_gateway/nvenc.hpp"
#include "aether_vehicle_gateway/ros_adapter.hpp"

namespace aether_vehicle_gateway
{
namespace nv = aether_nv12_frame;
using namespace std::chrono_literals;
using Notice = nv::msg::Nv12Frame;
using Result = nv::msg::VisionFrameResult;
using Endpoint = aether_task_executor::msg::VisionEndpoint;
using Clock = std::chrono::steady_clock;

struct HevcPreview::Input
{
  std::mutex mutex;
  std::condition_variable wake;
  Notice::ConstSharedPtr notice;
  Endpoint::ConstSharedPtr endpoint;
  std::deque<Result::ConstSharedPtr> results;
};

HevcPreview::HevcPreview(RosAdapter & node)
: ros_(node), path_(node.declare_parameter<std::string>("nv12_socket", "/run/aether-camera/nv12.sock")),
  thread_([this](std::stop_token stop) {run(stop);}) {}

HevcPreview::~HevcPreview() = default;

void HevcPreview::subscribe(bool recognition)
{
  std::lock_guard lock(mutex_);
  ++refs_;
  if (recognition) {++recognition_refs_;}
  idr_ = true;
  wake_.notify_one();
}

void HevcPreview::unsubscribe(bool recognition)
{
  std::lock_guard lock(mutex_);
  if (recognition && recognition_refs_) {--recognition_refs_;}
  if (refs_ && --refs_ == 0) {
    ++epoch_;
    latest_.reset();
  }
}

void HevcPreview::request_idr()
{
  std::lock_guard lock(mutex_);
  idr_ = true;
}

void HevcPreview::pause(bool paused)
{
  std::unique_lock lock(mutex_);
  paused_ = paused;
  ++epoch_;
  latest_.reset();
  wake_.notify_all();
  if (paused && !wake_.wait_for(lock, 1200ms, [this]{return !input_;})) {
    throw std::runtime_error("NV12 reader still draining");
  }
}

std::shared_ptr<const VehicleMedia::Frame> HevcPreview::frame() const
{
  std::lock_guard lock(mutex_);
  return latest_;
}

std::string HevcPreview::error() const
{
  std::lock_guard lock(mutex_);
  return error_;
}

void HevcPreview::run(std::stop_token stop)
{
  while (!stop.stop_requested()) {
    std::unique_lock lock(mutex_);
    input_.reset();
    latest_.reset();
    wake_.notify_all();
    if (!wake_.wait(lock, stop, [this] {return refs_ != 0 && !paused_;})) {return;}
    const auto epoch = epoch_;
    const auto encoder = ++encoder_;
    auto input = input_ = std::make_shared<Input>();
    latest_.reset();
    idr_ = true;
    lock.unlock();
    bool encoding = false;
    try {
      const auto qos = rclcpp::SensorDataQoS().keep_last(2);
      auto notices = ros_.create_subscription<Notice>(nv::frame_topic, qos,
        [input](Notice::ConstSharedPtr d) {
          std::lock_guard guard(input->mutex);
          input->notice = std::move(d);
          input->wake.notify_one();
        });
      rclcpp::Subscription<Result>::SharedPtr results;
      rclcpp::Subscription<Endpoint>::SharedPtr status;
      nv::Reader reader;
      if (!reader.connect(path_, 200)) {
        std::this_thread::sleep_for(100ms);
        continue;
      }
      const auto & f = reader.format();
      if (f.width != 1280 || f.height != 720) {throw std::runtime_error("NV12 size");}
      encoding = true;
      NvencH265 codec(reader, {});
      encoding = false;
      auto last_idr = Clock::time_point{};
      auto last = Clock::now();
      while (!stop.stop_requested()) {
        bool want_results;
        {
          std::lock_guard guard(mutex_);
          if (epoch != epoch_) {break;}
          want_results = recognition_refs_ != 0;
        }
        if (want_results && !results) {
          status = ros_.create_subscription<Endpoint>("/vision/control/status", rclcpp::QoS(1),
            [input, clock = ros_.get_clock()](Endpoint::ConstSharedPtr e) {
              if (e->stamp.sec < 0 || e->stamp.nanosec >= 1000000000U) {return;}
              const rclcpp::Time stamp(e->stamp);
              const auto age = clock->now().nanoseconds() - stamp.nanoseconds();
              if (age < -25000000 || age > 500000000) {return;}
              std::lock_guard guard(input->mutex);
              const auto & old = input->endpoint;
              if (old && (stamp <= rclcpp::Time(old->stamp) ||
                (old->endpoint_id == e->endpoint_id && old->controller_id == e->controller_id &&
                old->generation > e->generation))) {return;}
              if (e->input_locked || e->status != Endpoint::READY ||
                (old && (old->endpoint_id != e->endpoint_id || old->controller_id != e->controller_id ||
                old->generation != e->generation || old->vision_id != e->vision_id)))
              {
                input->results.clear();
              }
              input->endpoint = std::move(e);
            });
          results = ros_.create_subscription<Result>("/vision/results/frame", qos,
            [input](Result::ConstSharedPtr r) {
              std::lock_guard guard(input->mutex);
              const auto & e = input->endpoint;
              if (e && (e->input_locked || e->status != Endpoint::READY)) {return;}
              input->results.push_back(std::move(r));
              if (input->results.size() > 16) {input->results.pop_front();}
            });
        } else if (!want_results && results) {
          results.reset();
          status.reset();
          std::lock_guard guard(input->mutex);
          input->results.clear();
          input->endpoint.reset();
        }
        Notice::ConstSharedPtr d;
        {
          std::unique_lock guard(input->mutex);
          input->wake.wait_for(guard, 40ms, [&] {return !!input->notice;});
          d = std::exchange(input->notice, {});
        }
        if (Clock::now() - last > 1s || !reader.connected() ||
          (d && d->generation != reader.generation())) {break;}
        if (!d || d->stamp_ns <= 0 || d->stamp_ns / 1000000000 > INT32_MAX) {continue;}
        const auto age = ros_.now().nanoseconds() - d->stamp_ns;
        if (age < 0 || age > 500000000) {continue;}
        const auto source = nv::claim_frame(reader, *d);
        if (!source) {continue;}
        bool force = false;
        {
          std::lock_guard guard(mutex_);
          if (Clock::now() - last_idr >= 250ms) {force = std::exchange(idr_, false);}
        }
        encoding = true;
        auto au = codec.encode(*source, force);
        if (au.keyframe) {last_idr = Clock::now();}
        if (au.annex_b.size() > 1048576) {throw std::runtime_error("HEVC AU size");}
        auto out = std::make_shared<VehicleMedia::Frame>();
        out->encoder = encoder;
        out->au_seq = au.sequence;
        out->keyframe = au.keyframe;
        out->payload = std::move(au.annex_b);
        out->header = {{"width_px", f.width}, {"height_px", f.height}, {"frame_id", f.optical_frame},
          {"camera_id", au.camera_id}, {"generation", std::to_string(au.source.generation)},
          {"seq", std::to_string(au.source.seq)}, {"stamp_ns", std::to_string(au.source.stamp_ns)},
          {"pts_us", std::to_string(au.pts_us)}, {"keyframe", au.keyframe},
          {"au_seq", std::to_string(au.sequence)},
          {"matrix", f.matrix == nv::Matrix::bt709 ? "bt709" : "bt601"},
          {"range", f.range == nv::Range::full ? "full" : "limited"},
          {"stamp", {{"sec", d->stamp_ns / 1000000000}, {"nanosec", d->stamp_ns % 1000000000}, {"clock", "ros"}}}};
        encoding = false;
        last = Clock::now();
        std::lock_guard guard(mutex_);
        if (epoch_ != epoch) {break;}
        error_ = "SOURCE_LOST";
        out->sequence = ++sequence_;
        latest_ = std::move(out);
      }
    } catch (const std::exception &) {
      {
        std::lock_guard guard(mutex_);
        if (epoch == epoch_) {
          latest_.reset();
          error_ = encoding ? "ENCODER_FAILED" : "SOURCE_LOST";
        }
      }
      std::this_thread::sleep_for(150ms);
    }
  }
}

Json HevcPreview::recognition(const Json & h, const std::string & vehicle) const
{
  std::shared_ptr<Input> input;
  {
    std::lock_guard guard(mutex_);
    input = input_;
  }
  if (!input) {return nullptr;}
  Result::ConstSharedPtr match;
  Endpoint::ConstSharedPtr e;
  {
    std::lock_guard guard(input->mutex);
    e = input->endpoint;
    if (!e || e->input_locked || e->status != Endpoint::READY || e->vehicle_id != vehicle) {return nullptr;}
    if (input->results.empty()) {return nullptr;}
    const auto seq = std::stoull(h.at("seq").get_ref<const std::string &>());
    for (const auto & r : input->results) {
      if (r->seq == seq && r->vehicle_id == vehicle &&
        r->camera_id == h.at("camera_id").get_ref<const std::string &>() &&
        std::to_string(r->generation) == h.at("generation").get_ref<const std::string &>() &&
        std::to_string(r->stamp_ns) == h.at("stamp_ns").get_ref<const std::string &>() &&
        r->width == h.at("width_px") &&
        r->height == h.at("height_px") && r->vision_id == e->vision_id &&
        r->command_generation == e->generation && r->endpoint_id == e->endpoint_id)
      {
        match = r;
        break;
      }
    }
  }
  const auto age = ros_.age_ms(e->stamp);
  if (!match || !age || *age > 500 || e->endpoint_id.empty() || !e->generation ||
    ros_.now().nanoseconds() - match->stamp_ns > 500000000) {return nullptr;}
  const auto & r = *match;
  if (r.status < Result::OK || r.status > Result::INVALID ||
    (r.status == Result::OK) == r.targets.empty()) {return nullptr;}
  Json targets = Json::array();
  static const std::regex tag("tag36h11:[0-9]{1,10}");
  for (const auto & t : r.targets) {
    if (!((r.vision_id == 1 && std::regex_match(t.label, tag)) ||
      (r.vision_id == 2 && t.label == "QR")) ||
      !std::ranges::all_of(t.corners_xy, [](float v) {return std::isfinite(v);}) ||
      (t.distance_valid && (!std::isfinite(t.distance_m) || t.distance_m < 0)) ||
      (t.confidence_valid && !(t.confidence >= 0 && t.confidence <= 1))) {return nullptr;}
    targets.push_back({{"label",t.label},{"corners_xy",t.corners_xy},
      {"distance_valid",t.distance_valid},{"distance_m",t.distance_valid ? t.distance_m : 0},
      {"confidence_valid",t.confidence_valid},{"confidence",t.confidence_valid ? t.confidence : 0}});
  }
  return {{"type","recognition"},{"vehicle_id",vehicle},{"camera_id",r.camera_id},
    {"generation",h.at("generation")},{"seq",h.at("seq")},{"stamp_ns",h.at("stamp_ns")},
    {"pts_us",h.at("pts_us")},{"width",r.width},{"height",r.height},{"vision_id",r.vision_id},
    {"endpoint_id",r.endpoint_id},{"command_generation",std::to_string(r.command_generation)},
    {"status",r.status},{"targets",std::move(targets)}};
}
}
