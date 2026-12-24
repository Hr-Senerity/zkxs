#pragma once

#include "zkxs_vision_control/tracker.hpp"

#include <zkxs_nv12_frame/cpu.hpp>
#include <zkxs_nv12_frame/descriptor.hpp>
#include <zkxs_nv12_frame/msg/vision_frame_result.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <zkxs_task_executor/msg/vision_command.hpp>
#include <zkxs_task_executor/msg/vision_endpoint.hpp>
#include <zkxs_velocity_arbiter/msg/arbiter_status.hpp>
#include <zkxs_velocity_arbiter/msg/authorized_twist.hpp>
#include <zkxs_velocity_arbiter/msg/speed_authorization.hpp>

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <deque>
#include <mutex>
#include <thread>

namespace zkxs_vision_control
{
class VisionNode : public rclcpp::Node
{
public:
  explicit VisionNode(zkxs_nv12_frame::Backend backend = zkxs_nv12_frame::Backend::dma_buf);
  ~VisionNode() override;

private:
  using Notice = zkxs_nv12_frame::msg::Nv12Frame;
  using Recognition = zkxs_nv12_frame::msg::VisionFrameResult;
  using Clock = std::chrono::steady_clock;
  using Image = sensor_msgs::msg::Image;
  using Jpeg = sensor_msgs::msg::CompressedImage;
  using Info = sensor_msgs::msg::CameraInfo;
  using Command = zkxs_task_executor::msg::VisionCommand;
  using Endpoint = zkxs_task_executor::msg::VisionEndpoint;
  using Arbiter = zkxs_velocity_arbiter::msg::ArbiterStatus;
  using Authorization = zkxs_velocity_arbiter::msg::SpeedAuthorization;
  using Twist = zkxs_velocity_arbiter::msg::AuthorizedTwist;

  struct Job
  {
    Image::ConstSharedPtr color, depth;
    Jpeg::ConstSharedPtr jpeg;
    Notice::ConstSharedPtr notice;
    Camera camera;
    Mount mount;
    Feature feature;
    double side;
    int64_t stamp;
    uint64_t revision;
  };

  struct Result
  {
    Camera camera;
    Mount mount;
    int64_t stamp;
    uint64_t revision;
    std::vector<Observation> observations;
    Notice::ConstSharedPtr notice;
    bool failed{};
  };

  void receive_command(const Command & command);
  void start_camera();
  void stop_camera();
  void invalidate_work();
  bool armed(int64_t now_ros, Clock::time_point now_steady);
  void submit(int64_t now_ros, Clock::time_point now_steady);
  void work(std::stop_token stop);
  void tick();
  void publish(Motion motion, int64_t stamp);
  void status();
  void recognize(const Result & result);

  std::string vehicle_, endpoint_, controller_;
  std::vector<uint32_t> ids_;
  double tag_side_, qr_side_, tag_distance_, qr_distance_;
  Feature feature_{Feature::none};
  uint8_t endpoint_state_{Endpoint::STOPPED};
  uint64_t generation_{}, epoch_{}, sequence_{}, revision_{};
  int64_t command_stamp_{}, arm_stamp_{}, last_frame_stamp_{}, submitted_{}, last_clock_{};
  int64_t last_wire_stamp_{};
  Clock::time_point next_publish_{}, input_deadline_{};
  Motion latest_motion_{};
  uint64_t motion_pool_{};
  bool moving_{}, input_locked_{};
  Clock::time_point command_received_{}, arbiter_received_{}, auth_received_{}, color_received_{};
  Arbiter arbiter_;
  Authorization authorization_;
  const std::string color_input_, nv12_socket_;
  const zkxs_nv12_frame::Backend backend_;
  std::atomic<uint64_t> pool_generation_{};
  Notice::ConstSharedPtr notice_;
  Image::ConstSharedPtr color_;
  Jpeg::ConstSharedPtr jpeg_;
  std::deque<Image::ConstSharedPtr> depth_;
  std::deque<Info::ConstSharedPtr> info_;
  Tracker tracker_;
  tf2_ros::Buffer tf_;
  tf2_ros::TransformListener listener_;
  rclcpp::Subscription<Command>::SharedPtr command_sub_;
  rclcpp::Subscription<Arbiter>::SharedPtr arbiter_sub_;
  rclcpp::Subscription<Authorization>::SharedPtr auth_sub_;
  rclcpp::Subscription<Image>::SharedPtr color_sub_, depth_sub_;
  rclcpp::Subscription<Jpeg>::SharedPtr jpeg_sub_;
  rclcpp::Subscription<Notice>::SharedPtr notice_sub_;
  rclcpp::Publisher<Recognition>::SharedPtr recognition_pub_;
  rclcpp::Subscription<Info>::SharedPtr info_sub_;
  rclcpp::Publisher<Endpoint>::SharedPtr endpoint_pub_;
  rclcpp::Publisher<Twist>::SharedPtr velocity_pub_;
  rclcpp::TimerBase::SharedPtr timer_, heartbeat_;
  std::mutex mutex_;
  std::condition_variable_any pending_;
  bool want_pool_{};
  uint64_t input_session_{};
  std::optional<Job> job_;
  std::optional<Result> result_;
  std::jthread worker_;
};
}
