#include <aether_velocity_arbiter/msg/speed_authorization.hpp>  // VISION source constant only
#include "aether_vision_control/vision_node.hpp"
#include "aether_vision_control/jpeg_gray.hpp"
#include "aether_vision_control/nv12_luma.hpp"

#include <cv_bridge/cv_bridge.hpp>
#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <tf2/LinearMath/Matrix3x3.hpp>

#include <algorithm>
#include <cmath>
#include <limits>
#include <random>
#include <ranges>
#include <stdexcept>

namespace aether_vision_control
{
namespace
{
using namespace std::chrono_literals;
namespace nv = aether_nv12_frame;
constexpr int64_t frame_age = 150000000;
constexpr auto publish_period = 50ms;
constexpr auto input_timeout = 3s;

rcl_interfaces::msg::ParameterDescriptor startup_only()
{
  rcl_interfaces::msg::ParameterDescriptor descriptor;
  descriptor.read_only = true;
  return descriptor;
}

int64_t ns(const builtin_interfaces::msg::Time & stamp)
{
  return static_cast<int64_t>(stamp.sec) * 1000000000 + stamp.nanosec;
}

bool fresh(int64_t now, int64_t stamp, int64_t timeout)
{
  return stamp > 0 && now - stamp >= -25000000 && now - stamp < timeout;
}

bool aligned(const sensor_msgs::msg::Image & depth, const sensor_msgs::msg::CameraInfo & color)
{
  return depth.header.frame_id == color.header.frame_id && depth.width == color.width &&
    depth.height == color.height && (depth.encoding == "16UC1" || depth.encoding == "32FC1");
}
}

VisionNode::VisionNode(nv::Backend backend)
: Node("aether_vision_control"),
  vehicle_(declare_parameter<std::string>("vehicle_id", "aether-001", startup_only())),
  tag_side_(declare_parameter("apriltag_side_m", -1.0, startup_only())),
  qr_side_(declare_parameter("qr_side_m", -1.0, startup_only())),
  tag_distance_(declare_parameter("apriltag_stop_m", -1.0, startup_only())),
  qr_distance_(declare_parameter("qr_follow_m", -1.0, startup_only())),
  color_input_(declare_parameter<std::string>("color_input", "raw", startup_only())),
  nv12_socket_(declare_parameter<std::string>(
    "nv12_socket", "/run/aether-camera/nv12.sock", startup_only())),
  backend_(backend),
  tf_(get_clock()), listener_(tf_)
{
  if (color_input_ == "nv12") {
    if (nv12_socket_.empty() || nv12_socket_.front() != '/' || nv12_socket_.size() >= 108 ||
      vehicle_.size() > 96)
    {
      throw std::invalid_argument("invalid NV12 socket path or vehicle ID");
    }
    recognition_pub_ = create_publisher<Recognition>(
      "/vision/results/frame", rclcpp::SensorDataQoS().keep_last(2));
  } else if (color_input_ != "raw" && color_input_ != "mjpg") {
    throw std::invalid_argument("color_input must be nv12, raw or mjpg");
  }
  if (vehicle_.empty()) {
    throw std::invalid_argument("Empty Vision vehicle ID");
  }
  std::random_device random;
  for (int i = 0; i < 4; ++i) {
    endpoint_ += std::to_string(random()) + "-";
  }
  // Launch omits an empty array because ROS YAML cannot infer its element type.
  const auto allowed = declare_parameter(
    "vision.allowed_features", std::vector<int64_t>{}, startup_only());
  const bool valid = std::ranges::all_of(allowed, [](int64_t id) {
    return id > 0 && id <= std::numeric_limits<int32_t>::max();
  });
  if (!valid) {
    RCLCPP_ERROR(get_logger(), "Invalid vision.allowed_features: expected IDs in 1..2147483647");
  }
  const auto enabled = [&](Feature feature, double side, double distance) {
    if (!(side >= 0 && side <= 2.0 && distance >= 0.25 && distance <= 3.0)) {
      RCLCPP_ERROR(get_logger(), "Vision feature %u disabled: invalid side [0,2] or distance [0.25,3] m",
        static_cast<uint32_t>(feature));
      return false;
    }
    return valid && std::ranges::find(allowed, static_cast<int64_t>(feature)) != allowed.end();
  };
  if (enabled(Feature::april_tag, tag_side_, tag_distance_) && tag_side_ > 0) {
    ids_.push_back(static_cast<uint32_t>(Feature::april_tag));
  }
  const bool aligned = declare_parameter("use_aligned_depth", true, startup_only());
  if (enabled(Feature::qr, qr_side_, qr_distance_) && (aligned || qr_side_ > 0)) {
    ids_.push_back(static_cast<uint32_t>(Feature::qr));
  }
  const auto reliable = rclcpp::QoS(1).reliable().durability_volatile();
  endpoint_pub_ = create_publisher<Endpoint>("/vision/control/status", reliable);
  velocity_pub_ = create_publisher<Twist>(
    "/vision/cmd_vel", rclcpp::QoS(1).best_effort().durability_volatile());
  command_sub_ = create_subscription<Command>(
    "/vision/control/command", reliable,
    [this](Command::ConstSharedPtr value) {receive_command(*value);});
  arbiter_sub_ = create_subscription<Arbiter>(
    "/control/arbiter_status", reliable, [this](Arbiter::ConstSharedPtr value) {
      if (fresh(now().nanoseconds(), ns(value->stamp), 250000000) &&
        ns(value->stamp) > ns(arbiter_.stamp))
      {
        arbiter_ = *value;
        arbiter_received_ = Clock::now();
        // A second status before the next tick must not hide a revocation.
        if (arm_stamp_ && !armed(now().nanoseconds(), arbiter_received_)) {
          endpoint_state_ = Endpoint::FAILED;
          stop_camera();
          invalidate_work();
          status();
        }
      }
    });
  worker_ = std::jthread([this](std::stop_token token) {work(token);});
  timer_ = create_wall_timer(10ms, [this] {tick();});
  heartbeat_ = create_wall_timer(100ms, [this] {status();});
}

void VisionNode::start_camera()
{
  const auto sensor_qos = rclcpp::SensorDataQoS().keep_last(2);
  // Exactly one color reader. Never subscribe to raw just to learn the JPEG dimensions.
  if (color_input_ == "nv12") {
    notice_sub_ = create_subscription<Notice>(
      nv::frame_topic, sensor_qos, [this](Notice::ConstSharedPtr value) {
        if (value->generation && value->generation == pool_generation_.load() &&
          value->seq && fresh(now().nanoseconds(), value->stamp_ns, frame_age) &&
          (!notice_ || notice_->generation != value->generation ||
          (value->seq > notice_->seq && value->stamp_ns > notice_->stamp_ns)))
        {
          notice_ = std::move(value);
          color_received_ = Clock::now();
        }
      });
    // VIC only starts when a reader is connected. Do not wait for a DDS frame to connect.
    {
      std::scoped_lock lock(mutex_);
      want_pool_ = true;
      ++input_session_;
    }
    pending_.notify_one();
  } else if (color_input_ == "mjpg") {
    jpeg_sub_ = create_subscription<Jpeg>(
      "/camera/color/image_raw/compressed", sensor_qos, [this](Jpeg::ConstSharedPtr value) {
        if (value->format == "jpeg" && fresh(now().nanoseconds(), ns(value->header.stamp), frame_age) &&
          (!jpeg_ || ns(value->header.stamp) > ns(jpeg_->header.stamp)))
        {
          jpeg_ = std::move(value);
          color_received_ = Clock::now();
        }
      });
  } else {
    color_sub_ = create_subscription<Image>(
      "/camera/color/image_raw", sensor_qos, [this](Image::ConstSharedPtr value) {
        if (fresh(now().nanoseconds(), ns(value->header.stamp), frame_age) &&
          (!color_ || ns(value->header.stamp) > ns(color_->header.stamp)))
        {
          color_ = std::move(value);
          color_received_ = Clock::now();
        }
      });
  }
  if (get_parameter("use_aligned_depth").as_bool()) {
    depth_sub_ = create_subscription<Image>(
      "/camera/depth/image_raw", sensor_qos, [this](Image::ConstSharedPtr value) {
        depth_.push_back(std::move(value));
        if (depth_.size() > 5) {
          depth_.pop_front();
        }
      });
  }
  info_sub_ = create_subscription<Info>(
    "/camera/color/camera_info", sensor_qos, [this](Info::ConstSharedPtr value) {
      info_.push_back(std::move(value));
      if (info_.size() > 5) {
        info_.pop_front();
      }
    });
}

void VisionNode::stop_camera()
{
  if (notice_sub_) {
    notice_sub_.reset();
    notice_.reset();
    {
      std::scoped_lock lock(mutex_);
      want_pool_ = false;
      ++input_session_;
      pool_generation_ = 0;
    }
    pending_.notify_one();
  }
  color_sub_.reset();
  jpeg_sub_.reset();
  jpeg_.reset();
  depth_sub_.reset();
  info_sub_.reset();
  color_.reset();
  depth_.clear();
  info_.clear();
}

VisionNode::~VisionNode()
{
  worker_.request_stop();
  pending_.notify_all();
  worker_.join();
}

void VisionNode::receive_command(const Command & command)
{
  const auto stamp = ns(command.stamp);
  if (command.vehicle_id != vehicle_ || command.controller_id.empty() ||
    command.generation == 0 || !fresh(now().nanoseconds(), stamp, 250000000) ||
    stamp <= command_stamp_)
  {
    return;
  }
  const bool same_controller = controller_ == command.controller_id;
  if ((same_controller && command.generation < generation_) ||
    (!same_controller && command.vision_id != 0))
  {
    return;
  }
  const bool next_generation = !same_controller || generation_ != command.generation;
  if (!next_generation &&
    (endpoint_state_ == Endpoint::FAILED || command.vision_id != static_cast<uint32_t>(feature_) ||
    (epoch_ && command.authorization_epoch != epoch_)))
  {
    return;
  }
  controller_ = command.controller_id;
  generation_ = command.generation;
  command_stamp_ = stamp;
  command_received_ = Clock::now();
  if (next_generation) {
    stop_camera();
    feature_ = static_cast<Feature>(command.vision_id);
    tracker_.reset(feature_);
    endpoint_state_ = feature_ == Feature::none ? Endpoint::STOPPED :
      (std::ranges::find(ids_, command.vision_id) != ids_.end() ? Endpoint::READY : Endpoint::FAILED);
    invalidate_work();
    if (endpoint_state_ == Endpoint::READY) {
      start_camera();
    }
  }
  if (epoch_ != command.authorization_epoch) {
    epoch_ = command.authorization_epoch;
    sequence_ = 0;
    invalidate_work();
  }
  status();
}

void VisionNode::invalidate_work()
{
  ++revision_;
  last_frame_stamp_ = 0;
  last_wire_stamp_ = 0;
  next_publish_ = {};
  input_deadline_ = {};
  latest_motion_ = {};
  motion_pool_ = 0;
  moving_ = false;
  input_locked_ = false;
  arm_stamp_ = 0;
  submitted_ = 0;
  std::scoped_lock lock(mutex_);
  job_.reset();
  result_.reset();
}

bool VisionNode::armed(int64_t now_ros, Clock::time_point now_steady)
{
  if (endpoint_state_ != Endpoint::READY || !epoch_ ||
    now_steady - command_received_ >= 250ms || !fresh(now_ros, command_stamp_, 250000000) ||
    now_steady - arbiter_received_ >= 250ms || !fresh(now_ros, ns(arbiter_.stamp), 250000000) ||
    arbiter_.source != aether_velocity_arbiter::msg::SpeedAuthorization::VISION ||
    arbiter_.estop_active || arbiter_.app_soft_estop_active ||
    arbiter_.lease_epoch != epoch_ || arbiter_.estop_latched || !arbiter_.health_fresh ||
    !arbiter_.drive_healthy ||
    (arbiter_.state != Arbiter::WAITING_FOR_COMMAND && arbiter_.state != Arbiter::DRIVING))
  {
    return false;
  }
  if (!arm_stamp_) {
    // Only the arbiter confirms a completed handoff after its stop dwell.
    if (arbiter_.state != Arbiter::WAITING_FOR_COMMAND) {
      return false;
    }
    arm_stamp_ = std::max(command_stamp_, ns(arbiter_.stamp));
    input_deadline_ = now_steady + input_timeout;
  }
  return true;
}

void VisionNode::submit(int64_t now_ros, Clock::time_point now_steady)
{
  if (!color_ && !jpeg_ && !notice_) {
    return;
  }
  const auto stamp = notice_ ? notice_->stamp_ns :
    ns(jpeg_ ? jpeg_->header.stamp : color_->header.stamp);
  if (notice_ && notice_->generation != pool_generation_.load()) {return;}
  if (stamp <= std::max({arm_stamp_, last_frame_stamp_, submitted_}) || !fresh(now_ros, stamp, frame_age)) {
    return;
  }
  const auto & frame = notice_ ? notice_->optical_frame :
    (jpeg_ ? jpeg_->header.frame_id : color_->header.frame_id);
  if (frame.empty()) {
    return;
  }
  const auto reverse_info = info_ | std::views::reverse;
  const auto calibration = std::ranges::find_if(reverse_info, [&](const auto & value) {
      return ns(value->header.stamp) == stamp && value->header.frame_id == frame &&
             value->width > 0 && value->height > 0 && value->width <= 4096 && value->height <= 4096 &&
             (!notice_ || (value->width == notice_->width && value->height == notice_->height)) &&
             (!color_ || (value->width == color_->width && value->height == color_->height));
    });
  if (calibration == reverse_info.end()) {
    return;
  }
  const auto & c = **calibration;
  const bool fisheye = c.distortion_model == "equidistant";
  if ((fisheye && c.d.size() != 4) ||
    (!fisheye && !c.distortion_model.empty() && c.distortion_model != "plumb_bob" &&
    c.distortion_model != "rational_polynomial"))
  {
    return;
  }
  Image::ConstSharedPtr matched;
  auto minimum = int64_t{30000001};
  for (const auto & candidate : depth_) {
    const auto difference = std::abs(ns(candidate->header.stamp) - stamp);
    if (difference < minimum && aligned(*candidate, c)) {
      minimum = difference;
      matched = candidate;
    }
  }
  if (depth_sub_ && minimum != 0 && now_steady - color_received_ < 20ms) {
    return;
  }
  geometry_msgs::msg::TransformStamped transform;
  try {
    transform = tf_.lookupTransform("base_link", frame, rclcpp::Time(stamp, RCL_ROS_TIME));
  } catch (const tf2::TransformException &) {
    return;
  }
  const auto & t = transform.transform.translation;
  const auto & q = transform.transform.rotation;
  const auto norm = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w;
  if (!std::isfinite(t.x) || !std::isfinite(t.y) || !std::isfinite(t.z) ||
    !(norm > 0.99 && norm < 1.01))
  {
    return;
  }
  const tf2::Matrix3x3 rotation(tf2::Quaternion(q.x, q.y, q.z, q.w));
  Mount mount{cv::Matx33d(
    rotation[0][0], rotation[0][1], rotation[0][2],
    rotation[1][0], rotation[1][1], rotation[1][2],
    rotation[2][0], rotation[2][1], rotation[2][2]), {t.x, t.y, t.z}};
  Camera camera{cv::Matx33d(c.k.data()), c.d,
    cv::Size(static_cast<int>(c.width), static_cast<int>(c.height)), fisheye};
  const auto side = feature_ == Feature::april_tag ? tag_side_ : qr_side_;
  submitted_ = stamp;
  {
    std::scoped_lock lock(mutex_);
    job_ = Job{color_, matched, jpeg_, notice_, std::move(camera), mount, feature_, side, stamp, revision_};
  }
  pending_.notify_one();
}

void VisionNode::work(std::stop_token stop)
{
  Detector detector;
  cv::Mat luma;  // Worker-owned, reused across same-size NV12 frames.
  nv::Reader reader;
  uint64_t session = 0;
  while (!stop.stop_requested()) {
    std::unique_lock lock(mutex_);
    const auto ready = [&] {return job_.has_value() || session != input_session_;};
    if (want_pool_) {
      pending_.wait_for(lock, stop, 20ms, ready);
    } else {
      pending_.wait(lock, stop, ready);
    }
    if (stop.stop_requested()) {return;}
    if (session != input_session_) {
      session = input_session_;
      reader.disconnect();
      pool_generation_ = 0;
    }
    if (want_pool_ && !reader.connected()) {
      pool_generation_ = 0;
      lock.unlock();
      try {
        reader.connect(nv12_socket_, 40);
      } catch (const std::exception & error) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "NV12: %s", error.what());
      }
      lock.lock();
      if (session != input_session_) {continue;}
      if (reader.connected()) {
        pool_generation_ = reader.generation();
      } else {
        job_.reset();
        continue;
      }
    }
    if (!job_) {continue;}
    auto job = std::move(*job_);
    job_.reset();
    lock.unlock();
    Result result{job.camera, job.mount, job.stamp, job.revision, {}, job.notice};
    try {
      if (!fresh(now().nanoseconds(), job.stamp, frame_age)) {
        continue;
      }
      cv_bridge::CvImageConstPtr raw;
      cv::Mat mono;
      std::vector<Detection> detections;
      if (job.notice) {
        luma.create(job.camera.size, CV_8UC1);
        const auto frame = nv::claim_frame(reader, *job.notice, 30);
        if (!frame) {
          if (!reader.connected()) {pool_generation_ = 0;}
          continue;
        }
        nv::CpuView view(reader.fd(frame->slot), reader.format(), backend_);
        const auto detect = [&](const cv::Mat & y) {
            if (stop.stop_requested() || !fresh(now().nanoseconds(), job.stamp, frame_age)) {return;}
            try {
              detections = detector.detect(job.feature, y);
            } catch (const std::exception & error) {
              result.failed = true;
              RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "Detection: %s", error.what());
            }
          };
        if (!consume_luma(luma, view, reader, *frame, detect)) {
          pool_generation_ = 0;
          continue;
        }
      } else if (job.jpeg) {
        mono = decode_gray_jpeg(job.jpeg->data, job.camera.size);
      } else {
        raw = cv_bridge::toCvShare(job.color, "mono8");
        mono = raw->image;
      }
      if ((!job.notice && mono.empty()) || !fresh(now().nanoseconds(), job.stamp, frame_age)) {
        continue;
      }
      if (!job.notice) {detections = detector.detect(job.feature, mono);}
      std::optional<Depth> depth;
      cv_bridge::CvImageConstPtr depth_image;
      if (job.depth) {
        try {
          depth_image = cv_bridge::toCvShare(job.depth);
          depth = Depth{depth_image->image, job.depth->encoding == "16UC1" ? 0.001 : 1.0,
            ns(job.depth->header.stamp)};
        } catch (const std::exception &) {
          // Invalid depth leaves the independent PnP path available.
        }
      }
      for (auto & observed : detections) {
        const auto geometry = estimate_marker(
          observed.corners, job.camera, job.stamp, job.side, depth, job.mount);
        result.observations.push_back({std::move(observed), geometry});
      }
    } catch (const std::exception & error) {
      if (job.notice) {
        // Never acknowledge a slot on uncertain CPU completion.
        reader.disconnect();
        pool_generation_ = 0;
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "NV12: %s", error.what());
        continue;
      }
      result.failed = true;
      result.observations.clear();
    }
    lock.lock();
    if (job.notice && !reader.connected()) {
      pool_generation_ = 0;
      continue;
    }
    if (session == input_session_) {result_ = std::move(result);}
  }
}

void VisionNode::tick()
{
  const auto time = now().nanoseconds();
  const auto steady = Clock::now();
  if (last_clock_ && time < last_clock_) {
    if (feature_ != Feature::none) {
      endpoint_state_ = Endpoint::FAILED;
    }
    command_stamp_ = 0;
    arbiter_ = Arbiter{};
    stop_camera();
    invalidate_work();
  }
  last_clock_ = time;
  if (endpoint_state_ == Endpoint::READY &&
    (steady - command_received_ >= 250ms || !fresh(time, command_stamp_, 250000000)))
  {
    endpoint_state_ = Endpoint::FAILED;
    stop_camera();
    invalidate_work();
  }
  if (!armed(time, steady)) {
    if (arm_stamp_) {
      endpoint_state_ = Endpoint::FAILED;
      stop_camera();
      invalidate_work();
    }
    return;
  }
  // Latch before accepting any late recovery frame. Only a new session clears it.
  if (!input_locked_ && steady >= input_deadline_) {
    input_locked_ = true;
    stop_camera();
    RCLCPP_ERROR(get_logger(), "No valid vision input for 3 s: holding zero until stop and re-enable");
  }
  if (!input_locked_) {
    submit(time, steady);
  }
  std::optional<Result> result;
  {
    std::scoped_lock lock(mutex_);
    result.swap(result_);
  }
  if (!input_locked_ && result && result->revision == revision_ &&
    (!result->notice || result->notice->generation == pool_generation_.load()) &&
    result->stamp > std::max(arm_stamp_, last_frame_stamp_) && fresh(time, result->stamp, frame_age))
  {
    const auto previous = tracker_.state();
    const auto distance = feature_ == Feature::april_tag ? tag_distance_ : qr_distance_;
    Motion motion;
    try {
      motion = tracker_.update(
        result->observations, result->camera, result->mount, distance,
        arbiter_.standstill_confirmed, result->stamp);
    } catch (const cv::Exception &) {
      result->failed = true;
      tracker_.update({}, result->camera, result->mount, distance, false, result->stamp);
    }
    if (tracker_.state() != previous) {
      RCLCPP_INFO(get_logger(), "Vision feature %u tracking state %d",
        static_cast<uint32_t>(feature_), static_cast<int>(tracker_.state()));
    }
    if (!result->failed) {
      last_frame_stamp_ = result->stamp;
      input_deadline_ = steady + input_timeout -
        std::chrono::nanoseconds(std::max<int64_t>(0, time - result->stamp));
    }
    latest_motion_ = result->failed ? Motion{} : motion;
    motion_pool_ = result->notice ? result->notice->generation : 0;
    if (result->notice) {recognize(*result);}
  }
  // Keep the arbiter's 200 ms watchdog independent of the image cadence.
  // Never turn a cached motion into a new command by refreshing its stamp.
  const auto sent_at = now().nanoseconds();
  const bool usable = !input_locked_ && fresh(sent_at, last_frame_stamp_, frame_age) &&
    (!motion_pool_ || motion_pool_ == pool_generation_.load());
  if (!usable) {
    latest_motion_ = {};
    if (last_frame_stamp_) {
      tracker_.update({}, {}, {}, 0, false, time);
      last_frame_stamp_ = 0;
    }
  }
  const bool move = latest_motion_.forward != 0 || latest_motion_.yaw_rate != 0;
  const bool stop_now = moving_ && !move;
  if (!stop_now && steady < next_publish_ && sent_at - last_wire_stamp_ < frame_age) {
    return;
  }
  // A delayed image can precede a zero heartbeat. Let subsequent frames
  // catch up without advancing the wire stamp past every new capture.
  const auto stamp = move ? last_frame_stamp_ : sent_at;
  if (stamp <= last_wire_stamp_) {return;}
  publish(latest_motion_, stamp);
  moving_ = move;
  last_wire_stamp_ = stamp;
  next_publish_ = (steady >= next_publish_ && steady - next_publish_ < publish_period ?
    next_publish_ : steady) + publish_period;
}

void VisionNode::publish(Motion motion, int64_t stamp)
{
  Twist output;
  output.lease_epoch = epoch_;
  output.seq = ++sequence_;
  output.command.header.stamp = rclcpp::Time(stamp);
  output.command.header.frame_id = "base_link";
  output.command.twist.linear.x = motion.forward;
  output.command.twist.angular.z = motion.yaw_rate;
  velocity_pub_->publish(output);
}

void VisionNode::status()
{
  Endpoint output;
  output.stamp = now();
  output.vehicle_id = vehicle_;
  output.endpoint_id = endpoint_;
  output.controller_id = controller_;
  output.generation = generation_;
  output.vision_id = static_cast<uint32_t>(feature_);
  output.status = endpoint_state_;
  output.input_locked = endpoint_state_ == Endpoint::READY && input_locked_;
  output.available_vision_ids = ids_;
  endpoint_pub_->publish(output);
}
}
