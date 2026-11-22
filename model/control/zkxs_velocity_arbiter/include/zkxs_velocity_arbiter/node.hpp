#pragma once

#include <string>

#include "geometry_msgs/msg/twist_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "zkxs_velocity_arbiter/arbiter.hpp"
#include "zkxs_velocity_arbiter/msg/arbiter_status.hpp"
#include "zkxs_velocity_arbiter/msg/authorized_twist.hpp"
#include "zkxs_velocity_arbiter/msg/direct_motion_guard.hpp"
#include "zkxs_velocity_arbiter/msg/drive_safety.hpp"
#include "zkxs_velocity_arbiter/msg/speed_authorization.hpp"
#include "zkxs_velocity_arbiter/srv/reset_estop.hpp"
#include "zkxs_velocity_arbiter/srv/set_soft_estop.hpp"

namespace zkxs_velocity_arbiter
{
class ArbiterNode : public rclcpp::Node
{
public:
  ArbiterNode();

private:
  using Twist = geometry_msgs::msg::TwistStamped;
  using Reset = std_srvs::srv::Trigger;

  Limits parameters();
  Time sample_time();
  Command decode(const Twist & message, uint64_t epoch = 0, uint64_t seq = 0, bool deadman = false);
  void publish();
  msg::ArbiterStatus status_message(Time stamp, const Output & result);

  Arbiter arbiter_;
  std::string base_frame_;
  rclcpp::Publisher<Twist>::SharedPtr output_;
  rclcpp::Publisher<msg::ArbiterStatus>::SharedPtr status_;
  rclcpp::Subscription<Twist>::SharedPtr nav_;
  rclcpp::Subscription<msg::AuthorizedTwist>::SharedPtr vision_, teleop_;
  rclcpp::Subscription<msg::DriveSafety>::SharedPtr health_;
  rclcpp::Subscription<msg::DirectMotionGuard>::SharedPtr guard_;
  rclcpp::Subscription<msg::SpeedAuthorization>::SharedPtr auth_;
  rclcpp::Service<Reset>::SharedPtr reset_;
  rclcpp::Service<srv::ResetEstop>::SharedPtr checked_reset_;
  rclcpp::Service<srv::SetSoftEstop>::SharedPtr soft_estop_;
  rclcpp::TimerBase::SharedPtr timer_;
};
}
