#include "zkxs_vision_control/vision_node.hpp"
#include "zkxs_vision_control/jpeg_gray.hpp"

#include <cv_bridge/cv_bridge.hpp>
#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <tf2/LinearMath/Matrix3x3.hpp>

#include <algorithm>
#include <cmath>
#include <limits>
#include <random>
#include <ranges>
#include <stdexcept>

namespace zkxs_vision_control
{
namespace
{
using namespace std::chrono_literals;
constexpr int64_t frame_age = 150000000;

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

VisionNode::VisionNode()
: Node("zkxs_vision_control"),
  vehicle_(declare_parameter<std::string>("vehicle_id", "zkxs-001", startup_only())),
  tag_side_(declare_parameter("apriltag_side_m", -1.0, startup_only())),
  qr_side_(declare_parameter("qr_side_m", -1.0, startup_only())),
  tag_distance_(declare_parameter("apriltag_stop_m", -1.0, startup_only())),
  qr_distance_(declare_parameter("qr_follow_m", -1.0, startup_only())),
  color_input_(declare_parameter<std::string>("color_input", "raw", startup_only())),
  tf_(get_clock()), listener_(tf_)
{
  if (color_input_ != "raw" && color_input_ != "mjpg") {
    throw std::invalid_argument("color_input must be raw or mjpg");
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
  if (enabled(Feature::qr, qr_side_, qr_distance_)) {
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
      }
    });
  auth_sub_ = create_subscription<Authorization>(
    "/control/speed_authorization", reliable, [this](Authorization::ConstSharedPtr value) {
      if (fresh(now().nanoseconds(), ns(value->stamp), 250000000) &&
        value->lease_epoch >= authorization_.lease_epoch &&
        ns(value->stamp) > ns(authorization_.stamp))
      {
        authorization_ = *value;
        auth_received_ = Clock::now();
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
  if (color_input_ == "mjpg") {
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
  depth_sub_ = create_subscription<Image>(
    "/camera/depth/image_raw", sensor_qos, [this](Image::ConstSharedPtr value) {
      depth_.push_back(std::move(value));
      if (depth_.size() > 5) {
        depth_.pop_front();
      }
    });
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
  last_sent_ = 0;
  arm_stamp_ = 0;
  submitted_ = 0;
  dropout_zero_ = false;
  std::scoped_lock lock(mutex_);
  job_.reset();
  result_.reset();
}

bool VisionNode::armed(int64_t now_ros, Clock::time_point now_steady)
{
  if (endpoint_state_ != Endpoint::READY || !epoch_ ||
    now_steady - command_received_ >= 250ms || !fresh(now_ros, command_stamp_, 250000000) ||
    now_steady - auth_received_ >= 250ms || !fresh(now_ros, ns(authorization_.stamp), 250000000) ||
    now_steady - arbiter_received_ >= 250ms || !fresh(now_ros, ns(arbiter_.stamp), 250000000) ||
    authorization_.source != Authorization::VISION || authorization_.lease_epoch != epoch_ ||
    !authorization_.handoff_complete || arbiter_.source != Authorization::VISION ||
    arbiter_.lease_epoch != epoch_ || arbiter_.estop_latched || !arbiter_.health_fresh ||
    !arbiter_.drive_healthy ||
    (arbiter_.state != Arbiter::WAITING_FOR_COMMAND && arbiter_.state != Arbiter::DRIVING))
  {
    return false;
  }
  if (!arm_stamp_) {
    if (arbiter_.state != Arbiter::WAITING_FOR_COMMAND) {
      return false;
    }
    arm_stamp_ = ns(arbiter_.stamp);
  }
  return true;
}

void VisionNode::submit(int64_t now_ros, Clock::time_point now_steady)
{
  if (!color_ && !jpeg_) {
    return;
  }
  const auto & header = jpeg_ ? jpeg_->header : color_->header;
  const auto stamp = ns(header.stamp);
  if (stamp <= std::max({arm_stamp_, last_sent_, submitted_}) || !fresh(now_ros, stamp, frame_age)) {
    return;
  }
  const auto & frame = header.frame_id;
  if (frame.empty()) {
    return;
  }
  const auto reverse_info = info_ | std::views::reverse;
  const auto calibration = std::ranges::find_if(reverse_info, [&](const auto & value) {
      return ns(value->header.stamp) == stamp && value->header.frame_id == frame &&
             value->width > 0 && value->height > 0 && value->width <= 4096 && value->height <= 4096 &&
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
  if (minimum != 0 && now_steady - color_received_ < 20ms) {
    return;
  }
  geometry_msgs::msg::TransformStamped transform;
  try {
    transform = tf_.lookupTransform("base_link", frame, rclcpp::Time(header.stamp));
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
    job_ = Job{color_, matched, jpeg_, std::move(camera), mount, feature_, side, stamp, revision_};
  }
  pending_.notify_one();
}

void VisionNode::work(std::stop_token stop)
{
  Detector detector;
  while (!stop.stop_requested()) {
    std::unique_lock lock(mutex_);
    if (!pending_.wait(lock, stop, [&] {return job_.has_value();})) {
      return;
    }
    auto job = std::move(*job_);
    job_.reset();
    lock.unlock();
    Result result{job.camera, job.mount, job.stamp, job.revision, {}};
    try {
      if (!fresh(now().nanoseconds(), job.stamp, frame_age)) {
        continue;
      }
      cv_bridge::CvImageConstPtr raw;
      cv::Mat mono;
      if (job.jpeg) {
        mono = decode_gray_jpeg(job.jpeg->data, job.camera.size);
      } else {
        raw = cv_bridge::toCvShare(job.color, "mono8");
        mono = raw->image;
      }
      if (mono.empty() || !fresh(now().nanoseconds(), job.stamp, frame_age)) {
        continue;
      }
      std::optional<Depth> depth;
      if (job.depth) {
        try {
          const auto image = cv_bridge::toCvShare(job.depth);
          depth = Depth{image->image, job.depth->encoding == "16UC1" ? 0.001 : 1.0,
            ns(job.depth->header.stamp)};
        } catch (const std::exception &) {
          // Invalid depth leaves the independent PnP path available.
        }
      }
      for (auto & observed : detector.detect(job.feature, mono)) {
        const auto geometry = estimate_marker(
          observed.corners, job.camera, job.stamp, job.side, depth, job.mount);
        result.observations.push_back({std::move(observed), geometry});
      }
    } catch (const std::exception &) {
      result.observations.clear();
    }
    lock.lock();
    result_ = std::move(result);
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
    authorization_ = Authorization{};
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
  submit(time, steady);
  std::optional<Result> result;
  {
    std::scoped_lock lock(mutex_);
    result.swap(result_);
  }
  if (result && result->revision == revision_ &&
    result->stamp > std::max(arm_stamp_, last_sent_) && fresh(time, result->stamp, frame_age))
  {
    const auto previous = tracker_.state();
    const auto distance = feature_ == Feature::april_tag ? tag_distance_ : qr_distance_;
    Motion motion;
    try {
      motion = tracker_.update(
        result->observations, result->camera, result->mount, distance,
        arbiter_.standstill_confirmed, result->stamp);
    } catch (const cv::Exception &) {
      tracker_.update({}, result->camera, result->mount, distance, false, result->stamp);
    }
    if (tracker_.state() != previous) {
      RCLCPP_INFO(get_logger(), "Vision feature %u tracking state %d",
        static_cast<uint32_t>(feature_), static_cast<int>(tracker_.state()));
    }
    publish(motion, result->stamp);
    dropout_zero_ = false;
  } else if (last_sent_ && !dropout_zero_ && time - last_sent_ >= frame_age) {
    tracker_.update({}, {}, {}, 0, false, time);
    publish({}, time);
    dropout_zero_ = true;
  }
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
  last_sent_ = stamp;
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
  output.available_vision_ids = ids_;
  endpoint_pub_->publish(output);
}
}
