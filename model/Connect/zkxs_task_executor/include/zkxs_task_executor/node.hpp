#pragma once

#include <chrono>
#include <optional>

#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "zkxs_task_executor/journal.hpp"
#include "zkxs_task_executor/msg/control_lease.hpp"
#include "zkxs_task_executor/msg/readiness.hpp"
#include "zkxs_task_executor/msg/task_view.hpp"
#include "zkxs_task_executor/srv/get_task.hpp"
#include "zkxs_velocity_arbiter/msg/arbiter_status.hpp"
#include "zkxs_velocity_arbiter/msg/drive_safety.hpp"
#include "zkxs_velocity_arbiter/msg/speed_authorization.hpp"

namespace zkxs_task_executor
{
class TaskExecutor : public rclcpp::Node
{
public:
  TaskExecutor();

private:
  using Nav = nav2_msgs::action::NavigateToPose;
  using GoalHandle = rclcpp_action::ClientGoalHandle<Nav>;
  using Task = msg::TaskStatus;
  using Mutate = srv::MutateTask;
  using Get = srv::GetTask;
  using Arbiter = zkxs_velocity_arbiter::msg::ArbiterStatus;
  using Drive = zkxs_velocity_arbiter::msg::DriveSafety;
  using Authorization = zkxs_velocity_arbiter::msg::SpeedAuthorization;
  using Clock = std::chrono::steady_clock;
  using Millis = std::chrono::milliseconds;

  template<class Message>
  struct Input
  {
    Message message;
    Clock::time_point received;
  };

  struct Attempt
  {
    Clock::time_point started{Clock::now()}, sent_at{}, granted_at{}, stopped_at{}, cancel_at{};
    int64_t last_feedback_ns{-1}, zero_confirm_ns{0};
    GoalHandle::SharedPtr goal;
    uint64_t grant{0}, revoke{0};
    bool sent{false}, settled{false};
    uint8_t stop_result{0};
    const char * stop_reason{nullptr};
  };

  Millis duration(const char * name, int64_t fallback, int64_t maximum);
  void tick();
  void mutate(const Mutate::Request & req, Mutate::Response & out);
  void get(const Get::Request & req, Get::Response & out) const;
  void dispatch(Attempt & execution);
  void goal_reply(const std::string & id, uint64_t generation, GoalHandle::SharedPtr goal);
  void feedback(const std::string & id, uint64_t generation, const Nav::Feedback & fb);
  void result(const std::string & id, uint64_t generation, const GoalHandle::WrappedResult & result);
  void start_stop(uint8_t outcome, const char * reason, bool record = true);
  void advance_stop();
  void authorize(uint64_t epoch, uint8_t source);
  uint64_t allocate_epoch() const;
  bool accepted_arbiter(uint64_t epoch) const;
  bool matches(const std::string & id, uint64_t generation) const;
  bool estop() const;
  bool stopped() const;
  const char * readiness_error(const msg::MapBinding & binding) const;
  const char * start_error(const msg::MapBinding & binding) const;
  bool lease_matches(const Mutate::Request & req) const;
  template<class Message>
  bool fresh(const std::optional<Input<Message>> & input, Millis limit) const;
  template<class Message>
  void update(std::optional<Input<Message>> & slot, const Message & message, Millis limit);
  bool save();
  void transition(uint8_t status, const char * reason, bool record = true);
  void publish();
  void publish_view(bool task_changed = false);
  const char * resume_error(const Task & selected) const;
  Task & task();
  const Task & task() const;

  std::string vehicle_id_;
  Journal journal_;
  Millis readiness_timeout_, lease_timeout_, drive_timeout_, action_timeout_, stop_timeout_,
    arbiter_timeout_, task_timeout_;
  bool recovery_required_{false}, storage_failed_{false};
  std::optional<Input<msg::Readiness>> readiness_;
  std::optional<Input<msg::ControlLease>> lease_;
  std::optional<Input<Drive>> drive_;
  std::optional<Input<Arbiter>> arbiter_;
  std::optional<Attempt> attempt_;
  uint64_t highest_epoch_{0};
  int64_t last_ros_ns_{0};
  rclcpp_action::Client<Nav>::SharedPtr nav_;
  rclcpp::Publisher<Authorization>::SharedPtr authorization_;
  rclcpp::Publisher<Task>::SharedPtr status_;
  rclcpp::Publisher<msg::TaskView>::SharedPtr view_;
  std::string last_resume_block_;
  rclcpp::Subscription<msg::Readiness>::SharedPtr readiness_sub_;
  rclcpp::Subscription<msg::ControlLease>::SharedPtr lease_sub_;
  rclcpp::Subscription<Drive>::SharedPtr drive_sub_;
  rclcpp::Subscription<Arbiter>::SharedPtr arbiter_sub_;
  rclcpp::Service<Mutate>::SharedPtr mutate_server_;
  rclcpp::Service<Get>::SharedPtr get_server_;
  rclcpp::TimerBase::SharedPtr timer_;
};
}
