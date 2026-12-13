#ifdef ZKXS_HEVC
#include "zkxs_vehicle_gateway/hevc_preview.hpp"
#endif
#include "zkxs_vehicle_gateway/media.hpp"
#include "zkxs_vehicle_gateway/depth_rvl.hpp"

#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <cstring>
#include <thread>
#include <unordered_set>

#include <opencv2/imgproc.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <tf2/LinearMath/Transform.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <zstd.h>

#include "zkxs_vehicle_gateway/maps.hpp"
#include "zkxs_vehicle_gateway/ros_adapter.hpp"

namespace zkxs_vehicle_gateway
{
namespace
{
using namespace std::chrono_literals;
using Img = sensor_msgs::msg::Image;
using Cloud = sensor_msgs::msg::PointCloud2;
using Header = std_msgs::msg::Header;

tf2::Transform matrix(const geometry_msgs::msg::Transform & t)
{
  return tf2::Transform(tf2::Quaternion(t.rotation.x,t.rotation.y,t.rotation.z,t.rotation.w),
    tf2::Vector3(t.translation.x,t.translation.y,t.translation.z));
}

Json header(const Header & value)
{
  return {{"stamp", {{"sec", value.stamp.sec}, {"nanosec", value.stamp.nanosec}, {"clock", "ros"}}},
    {"frame_id", value.frame_id}};
}

constexpr std::array<std::size_t,3> bytes{0,depth_rvl_limit,25600};

cv::Mat depth_pixels(const Img & input)
{
  const auto encoding = std::string_view(input.encoding);
  int format{};
  if (encoding == "16UC1" || encoding == "mono16" || encoding == "32FC1") {
    format = encoding == "32FC1" ? CV_32FC1 : CV_16UC1;
  } else {
    return {};
  }
  if (!input.width || !input.height || input.width > 4096 || input.height > 4096 ||
    static_cast<std::uint64_t>(input.width) * CV_ELEM_SIZE(format) > input.step ||
    static_cast<std::uint64_t>(input.step) * input.height > input.data.size() ||
    (input.is_bigendian != (std::endian::native == std::endian::big)))
  {
    return {};
  }
  cv::Mat raw(input.height,input.width,format,const_cast<unsigned char *>(input.data.data()),input.step);
  const double ratio = std::min({1., 320./input.width,
    180./input.height});
  cv::Mat result;
  cv::resize(raw, result, cv::Size(std::max(1,int(input.width*ratio)),
      std::max(1,int(input.height*ratio))), 0., 0., cv::INTER_NEAREST);
  if (format == CV_32FC1) {
    cv::Mat millimeters(result.rows,result.cols,CV_16UC1);
    for (int y=0; y<result.rows; ++y) {
      for (int x=0; x<result.cols; ++x) {
        const auto m = result.at<float>(y,x);
        millimeters.at<std::uint16_t>(y,x) = std::isfinite(m) && m >= .001f && m <= 65.535f ?
          static_cast<std::uint16_t>(std::lround(m*1000.)) : 0;
      }
    }
    return millimeters;
  }
  return result;
}

std::shared_ptr<VehicleMedia::Frame> encode_depth(const Img & input)
{
  auto pixels = depth_pixels(input);
  if (pixels.empty() || input.header.frame_id.empty()) {
    return {};
  }
  if (!pixels.isContinuous()) {return {};}
  auto encoded = encode_depth_rvl({pixels.ptr<std::uint16_t>(), pixels.total()});
  if (encoded.empty() || encoded.size() > bytes[1]) {
    return {};
  }
  auto out = std::make_shared<VehicleMedia::Frame>();
  out->header = header(input.header);
  out->header["width_px"] = pixels.cols;
  out->header["height_px"] = pixels.rows;
  out->header.update(Json{{"depth_unit_m",.001},{"invalid_value",0},{"aligned_to_rgb",false}});
  out->payload = std::move(encoded);
  return out;
}
}

struct VehicleMedia::Impl
{
  Impl(RosAdapter & node) : ros(node),
    enabled(node.declare_parameter("enable_media_preview", false)),
    depth_name(node.declare_parameter("depth_preview_topic", std::string("/camera/depth/image_raw")))
  {
    if (!enabled) {
      return;
    }
#ifdef ZKXS_HEVC
    if (node.declare_parameter("enable_nv12_preview", true)) {
      video = std::make_unique<HevcPreview>(node);
    }
#endif
    tf = std::make_shared<tf2_ros::Buffer>(ros.get_clock());
    listener = std::make_unique<tf2_ros::TransformListener>(*tf, ros.shared_from_this(), false);
    worker = std::jthread([this](std::stop_token token) {run(token);});
  }

  ~Impl()
  {
    worker.request_stop();
    if (worker.joinable()) {
      worker.join();
    }
  }

  std::shared_ptr<Frame> encode_cloud(const Cloud & cloud)
  {
    if (cloud.header.frame_id.empty() ||
      cloud.is_bigendian != (std::endian::native == std::endian::big) || cloud.point_step < 12 ||
      !cloud.width || !cloud.height || cloud.data.size() > 32*1024*1024 ||
      static_cast<std::uint64_t>(cloud.width)*cloud.point_step > cloud.row_step ||
      static_cast<std::uint64_t>(cloud.row_step)*cloud.height > cloud.data.size())
    {
      return {};
    }
    std::array<unsigned,3> offsets{};
    for (unsigned axis=0; axis<3; ++axis) {
      const std::string name(1,"xyz"[axis]);
      auto field = std::ranges::find_if(cloud.fields,[&](const auto & f) {
          return f.name == name && f.datatype == sensor_msgs::msg::PointField::FLOAT32;
        });
      if (field == cloud.fields.end() || field->offset > cloud.point_step - 4) {
        return {};
      }
      offsets[axis] = field->offset;
    }
    const auto time = rclcpp::Time(cloud.header.stamp);
    const auto base = cloud.header.frame_id == "base_link" ? tf2::Transform::getIdentity() :
      matrix(tf->lookupTransform("base_link",cloud.header.frame_id,time).transform);
    std::unordered_set<std::uint32_t> seen;
    std::string triples;
    triples.reserve(4096*6);
    const auto count = std::size_t(cloud.width)*cloud.height;
    const auto step = std::max<std::size_t>(1,count/24000);
    for (std::size_t i=0; i<count && triples.size()<4096*6; i+=step) {
      const auto * ptr = cloud.data.data() + i/cloud.width*cloud.row_step + i%cloud.width*cloud.point_step;
      std::array<float,3> xyz;
      for (unsigned a=0; a<3; ++a) {
        std::memcpy(&xyz[a],ptr+offsets[a],sizeof(float));
      }
      if (!std::ranges::all_of(xyz, [](float f) {return std::isfinite(f);})) {
        continue;
      }
      const auto p = base * tf2::Vector3(xyz[0],xyz[1],xyz[2]);
      if (p.x()*p.x()+p.y()*p.y()>64. || p.z() < -.5 || p.z() > 2.) {
        continue;
      }
      const auto voxel = [](double v) {return static_cast<unsigned>(std::floor(v*10.)+100);};
      const auto key = (voxel(p.x()) << 16) | (voxel(p.y()) << 8) | voxel(p.z());
      if (!seen.insert(key).second) {
        continue;
      }
      for (const double v : {p.x(),p.y(),p.z()}) {
        const auto n = static_cast<std::uint16_t>(static_cast<std::int16_t>(std::lround(v*100.)));
        triples += static_cast<char>(n & 255);
        triples += static_cast<char>(n >> 8);
      }
    }
    if (triples.empty()) {
      return {};
    }
    std::string packed(ZSTD_compressBound(triples.size()),'\0');
    const auto size = ZSTD_compress(packed.data(),packed.size(),triples.data(),triples.size(),1);
    if (ZSTD_isError(size) || size > bytes[2]) {
      return {};
    }
    packed.resize(size);
    auto frame = std::make_shared<Frame>();
    frame->header = header(cloud.header);
    frame->header.update(Json{{"frame_id","base_link"},{"point_count",triples.size()/6},
      {"xyz_unit_m",.01},{"binding",nullptr},{"map_from_frame",nullptr}});
    const auto snapshot = ros.sample();
    if (snapshot.ready && snapshot.ready->localization_ready &&
      time.nanoseconds() > snapshot.binding_since_ns &&
      tf->canTransform("map","base_link",time))
    {
      const auto t = tf->lookupTransform("map","base_link",time).transform;
      frame->header["binding"] = binding_json(snapshot.ready->binding);
      frame->header["map_from_frame"] = {{"x_m",t.translation.x},{"y_m",t.translation.y},
        {"z_m",t.translation.z},{"qx",t.rotation.x},{"qy",t.rotation.y},
        {"qz",t.rotation.z},{"qw",t.rotation.w}};
    }
    frame->payload = std::move(packed);
    return frame;
  }

  void run(std::stop_token token)
  {
    using Clock = std::chrono::steady_clock;
    std::array<Clock::time_point,3> next{};
    while (!token.stop_requested()) {
      for (std::size_t stream=1; stream<3; ++stream) {
        const auto now = Clock::now();
        Img::ConstSharedPtr image;
        Cloud::ConstSharedPtr cloud;
        std::uint64_t generation{};
        {
          std::lock_guard lock(mutex);
          if (!refs[stream] || now < next[stream]) {
            continue;
          }
          generation = generations[stream];
          if (stream < 2) {
            image = std::exchange(images[stream],nullptr);
          } else {
            cloud = std::exchange(raw,nullptr);
          }
        }
        if (!image && !cloud) {
          continue;
        }
        next[stream] = now + 100ms;
        try {
          std::shared_ptr<Frame> result;
          if (image) {
            const auto age = ros.age_ms(image->header.stamp);
            if (age && *age < 1000) { result = encode_depth(*image); }
          } else {
            const auto age = ros.age_ms(cloud->header.stamp);
            if (age && *age < 1200) { result = encode_cloud(*cloud); }
          }
          if (result) {
            std::lock_guard lock(mutex);
            if (refs[stream] && generations[stream] == generation) {
              result->sequence = ++sequences[stream];
              frames[stream] = std::move(result);
            }
          }
        } catch (const std::exception &) {
          // A missing stamped transform or a malformed image drops only this frame.
        }
      }
      // Wake for the earliest active deadline. Keep polling for missing inputs.
      const auto now = Clock::now();
      auto wake = now + 20ms;
      {
        std::lock_guard lock(mutex);
        for (std::size_t i = 1; i < next.size(); ++i) {
          if (refs[i] && next[i] > now) {wake = std::min(wake, next[i]);}
        }
      }
      std::this_thread::sleep_until(wake);
    }
  }

  RosAdapter & ros;
  const bool enabled;
  const std::string depth_name;
#ifdef ZKXS_HEVC
  std::unique_ptr<HevcPreview> video;
#endif
  mutable std::mutex mutex;
  std::array<unsigned,3> refs{};
  std::array<std::uint64_t,3> sequences{},generations{};
  std::array<std::shared_ptr<const Frame>,3> frames;
  std::array<Img::ConstSharedPtr,2> images;
  Cloud::ConstSharedPtr raw;
  std::array<rclcpp::Subscription<Img>::SharedPtr,2> image_subs;
  rclcpp::Subscription<Cloud>::SharedPtr cloud_sub;
  std::shared_ptr<tf2_ros::Buffer> tf;
  std::unique_ptr<tf2_ros::TransformListener> listener;
  std::jthread worker;
};

VehicleMedia::VehicleMedia(RosAdapter & ros) : impl_(std::make_unique<Impl>(ros)) {}
VehicleMedia::~VehicleMedia() = default;
Json VehicleMedia::profiles() const
{
  if (!impl_->enabled) {
    return Json::array();
  }
  // Keep the legacy source ID. Resolve the same remap as retain() without creating a reader.
  const auto topic = impl_->ros.get_node_topics_interface()->resolve_topic_name("/rslidar_points");
  const auto kind = topic == "/rslidar_points_filtered" ? "filtered" :
    topic == "/rslidar_points" ? "raw" : "custom";
  Json profiles = Json::array({
    {{"stream_id","front_depth"},{"source","front_camera"},{"stream","depth"},{"encoding","rvl_depth_mm"},
      {"profile","depth_low"},{"max_fps",10},{"max_width_px",320},{"max_height_px",180},
      {"max_frame_bytes",bytes[1]}},
    {{"stream_id","airy_preview"},{"source","airy_raw"},{"stream","cloud"},{"encoding","xyz_i16le_zstd"},
      {"source_topic",topic},{"source_kind",kind},
      {"profile","cloud_low"},{"max_fps",10},{"max_points",4096},{"max_frame_bytes",bytes[2]}}
  });
#ifdef ZKXS_HEVC
  if (!impl_->video) {return profiles;}
  for (const auto * name : {"rgb_hevc","recognition_hevc"}) {
    profiles.push_back({{"stream_id","front_rgb"},{"source","front_camera"},{"stream","rgb"},
      {"encoding","hevc_annex_b"},{"profile",name},{"max_fps",30},{"max_width_px",1280},
      {"max_height_px",720},{"max_frame_bytes",1048576},{"bitrate_bps",4000000},{"idr_interval",30}});
  }
#endif
  return profiles;
}

void VehicleMedia::retain(std::size_t stream, [[maybe_unused]] bool recognition)
{
#ifdef ZKXS_HEVC
  if (!stream) {return impl_->video->subscribe(recognition);}
#endif
  std::lock_guard lock(impl_->mutex);
  if (impl_->refs.at(stream)++ != 0) {
    return;
  }
  const auto profile = ++impl_->generations[stream];
  auto * instance = impl_.get();
  if (stream < 2) {
    impl_->image_subs[stream] = impl_->ros.create_subscription<Img>(
      impl_->depth_name, rclcpp::SensorDataQoS(),
      [instance,stream,profile](Img::ConstSharedPtr msg) {
        std::lock_guard lock(instance->mutex);
        if (instance->refs[stream] && instance->generations[stream] == profile) {
          instance->images[stream] = std::move(msg);
        }
      });
  } else {
    impl_->cloud_sub = impl_->ros.create_subscription<Cloud>("/rslidar_points",rclcpp::SensorDataQoS(),
      [instance,profile](Cloud::ConstSharedPtr msg) {
        std::lock_guard lock(instance->mutex);
        if (instance->refs[2] && instance->generations[2] == profile) {
          instance->raw = std::move(msg);
        }
      });
  }
}

void VehicleMedia::release(std::size_t stream, [[maybe_unused]] bool recognition)
{
#ifdef ZKXS_HEVC
  if (!stream) {return impl_->video->unsubscribe(recognition);}
#endif
  std::lock_guard lock(impl_->mutex);
  if (!impl_->refs.at(stream) || --impl_->refs[stream] != 0) {
    return;
  }
  ++impl_->generations[stream];
  impl_->frames[stream].reset();
  if (stream < 2) {
    impl_->images[stream].reset();
    impl_->image_subs[stream].reset();
  } else {
    impl_->raw.reset();
    impl_->cloud_sub.reset();
  }
}

std::shared_ptr<const VehicleMedia::Frame> VehicleMedia::frame(std::size_t stream) const
{
  std::lock_guard lock(impl_->mutex);
#ifdef ZKXS_HEVC
  if (!stream) {return impl_->video->frame();}
#endif
  return impl_->frames.at(stream);
}

void VehicleMedia::request_idr()
{
#ifdef ZKXS_HEVC
  impl_->video->request_idr();
#endif
}

std::uint64_t VehicleMedia::live_reader() const
{
#ifdef ZKXS_HEVC
  if (impl_->video) {
    const auto frame = impl_->video->frame();
    if (frame) {
      const auto age = impl_->ros.now().nanoseconds() -
        std::stoll(frame->header.at("stamp_ns").get_ref<const std::string &>());
      if (age >= 0 && age < 500000000) {return frame->encoder;}
    }
  }
#endif
  return 0;
}

void VehicleMedia::pause_video([[maybe_unused]] bool paused) const
{
#ifdef ZKXS_HEVC
  if (impl_->video) {impl_->video->pause(paused);}
#endif
}

std::string VehicleMedia::video_error() const
{
#ifdef ZKXS_HEVC
  return impl_->video->error();
#else
  return "SOURCE_LOST";
#endif
}

Json VehicleMedia::recognition([[maybe_unused]] const Json & h,
  [[maybe_unused]] const std::string & vehicle) const
{
#ifdef ZKXS_HEVC
  return impl_->video->recognition(h, vehicle);
#else
  return nullptr;
#endif
}
}
