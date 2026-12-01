#pragma once

#include <chrono>
#include <optional>
#include <variant>

#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "nav2_msgs/action/navigate_through_poses.hpp"
#include "nav2_msgs/action/follow_path.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "tf2_ros/buffer.hpp"
#include "tf2_ros/transform_listener.hpp"
#include "zkxs_task_executor/journal.hpp"
#include "zkxs_task_executor/map_coordinator.hpp"
#include "zkxs_task_executor/msg/control_lease.hpp"
#include "zkxs_task_executor/msg/readiness.hpp"
#include "zkxs_task_executor/msg/task_view.hpp"
#include "zkxs_task_executor/msg/navigation_activity.hpp"
#include "zkxs_task_executor/srv/get_task.hpp"
#include "zkxs_task_executor/srv/begin_map_job.hpp"
#include "zkxs_task_executor/srv/teleop.hpp"
#include "zkxs_task_executor/srv/fleet_follow.hpp"
#include "zkxs_task_executor/srv/program_action.hpp"
#include "zkxs_velocity_arbiter/msg/arbiter_status.hpp"
#include "zkxs_velocity_arbiter/msg/authorized_twist.hpp"
#include "zkxs_velocity_arbiter/msg/direct_motion_guard.hpp"
#include "zkxs_velocity_arbiter/msg/drive_safety.hpp"
#include "zkxs_velocity_arbiter/msg/speed_authorization.hpp"

namespace zkxs_task_executor
{
class ProgramManager;
class BusinessProcesses;

class TaskExecutor : public rclcpp::Node
{
public:
  TaskExecutor();
  ~TaskExecutor() override;
  void configure_maps();
  void configure_teleop();
  void configure_follow_path();
  void configure_fleet_follow();
  void configure_program();

private:
  using Nav = nav2_msgs::action::NavigateToPose;
  using GoalHandle = rclcpp_action::ClientGoalHandle<Nav>;
  using Through = nav2_msgs::action::NavigateThroughPoses;
  using ThroughHandle = rclcpp_action::ClientGoalHandle<Through>;
  using Follow = nav2_msgs::action::FollowPath;
  using FollowHandle = rclcpp_action::ClientGoalHandle<Follow>;
  using ActiveGoal = std::variant<std::monostate, GoalHandle::SharedPtr, ThroughHandle::SharedPtr,
    FollowHandle::SharedPtr>;
  using Task = msg::TaskStatus;
  using Mutate = srv::MutateTask;
  using Fleet = srv::FleetFollow;
  using Get = srv::GetTask;
  using Arbiter = zkxs_velocity_arbiter::msg::ArbiterStatus;
  using Drive = zkxs_velocity_arbiter::msg::DriveSafety;
  using Authorization = zkxs_velocity_arbiter::msg::SpeedAuthorization;
  using Guard = zkxs_velocity_arbiter::msg::DirectMotionGuard;
  using DirectCommand = zkxs_velocity_arbiter::msg::AuthorizedTwist;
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
    ActiveGoal goal;
    std::size_t first_goal{};
    uint64_t grant{0}, revoke{0};
    uint64_t continue_generation{0};
    uint8_t short_sources{0};
    bool short_stop{false};
    bool sent{false}, settled{false};
    uint8_t stop_result{0};
    const char * stop_reason{nullptr};
  };

  Millis duration(const char * name, int64_t fallback, int64_t maximum);
  void tick();
  void configure_teleop_guard();
  void configure_motion_tf();
  void confirm_path_progress();
  bool costmap_clear();
  void tick_teleop();
  void stop_teleop();
  const char * teleop_request(const srv::Teleop::Request & request);
  void mutate(const Mutate::Request & req, Mutate::Response & out,
    const Fleet::Request * fleet = nullptr);
  void fleet_request(const Fleet::Request & req, Fleet::Response & out);
  const char * follow_guard_error() const;
  static std::optional<Clock::time_point> reference_deadline(const Fleet::Request & req);
  void publish_follow_goal();
  void get(const Get::Request & req, Get::Response & out) const;
  void dispatch(Attempt & execution);
  template<class Action>
  void send_goal(rclcpp_action::Client<Action> & client, const typename Action::Goal & goal);
  void goal_reply(const std::string & id, uint64_t generation, ActiveGoal goal);
  template<class Feedback>
  void feedback(const std::string & id, uint64_t generation, const Feedback & fb);
  void result(const std::string & id, uint64_t generation, rclcpp_action::ResultCode code,
    bool has_result, uint16_t error, std::string message);
  void start_stop(uint8_t outcome, const char * reason, bool record = true);
  void observe_estop();
  uint8_t direct_estop_sources() const;
  bool active_navigation_goal() const;
  const char * continue_error(const Task & selected) const;
  void advance_stop();
  void authorize(uint64_t epoch, uint8_t source, uint64_t continue_generation = 0);
  uint64_t allocate_epoch() const;
  bool accepted_arbiter(uint64_t epoch) const;
  bool matches(const std::string & id, uint64_t generation) const;
  bool estop() const;
  bool stopped() const;
  std::optional<std::string> prepare_program(const srv::ProgramAction::Request & request);
  const char * readiness_error(const msg::MapBinding & binding, bool through, bool follow) const;
  const char * start_error(const msg::MapBinding & binding, bool through, bool follow) const;
  bool lease_matches(const Mutate::Request & req) const;
  static int64_t stamp_ns(const builtin_interfaces::msg::Time & time);
  template<class Message>
  bool fresh(const std::optional<Input<Message>> & input, Millis limit) const
  {
    if (!input || Clock::now() - input->received >= limit) {
      return false;
    }
    const auto stamp = stamp_ns(input->message.stamp);
    const auto age = now().nanoseconds() - stamp;
    return stamp > 0 && age >= -25000000 && age < std::chrono::nanoseconds(limit).count();
  }
  template<class Message>
  void update(std::optional<Input<Message>> & slot, const Message & message, Millis limit)
  {
    const std::optional<Input<Message>> sample{Input<Message>{message, Clock::now()}};
    if (fresh(sample, limit) && (!slot || stamp_ns(message.stamp) > stamp_ns(slot->message.stamp))) {
      slot = sample;
    }
  }
  bool save();
  void transition(uint8_t status, const char * reason, bool record = true);
  void publish();
  void publish_view(bool task_changed = false);
  const char * resume_error(const Task & selected) const;
  Task & task();
  const Task & task() const;

  std::string vehicle_id_;
  Journal journal_;
  std::unique_ptr<BusinessProcesses> business_;
  std::unique_ptr<ProgramManager> programs_;
  Clock::time_point program_stop_deadline_{};
  uint64_t program_zero_epoch_{0};
  int64_t program_zero_stamp_{0};
  Millis readiness_timeout_, lease_timeout_, drive_timeout_, action_timeout_, stop_timeout_,
    arbiter_timeout_, task_timeout_;
  bool recovery_required_{false}, storage_failed_{false};
  std::optional<Input<msg::Readiness>> readiness_;
  std::optional<Input<msg::ControlLease>> lease_;
  std::optional<Input<Drive>> drive_;
  std::optional<Input<Arbiter>> arbiter_;
  std::optional<Attempt> attempt_;
  struct FleetReference
  {
    Fleet::Request last;
    Clock::time_point deadline;
  };
  std::optional<FleetReference> fleet_reference_;
  std::string fleet_tree_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr follow_goal_;
  rclcpp::Service<Fleet>::SharedPtr fleet_server_;
  rclcpp::TimerBase::SharedPtr fleet_watchdog_;
  uint64_t highest_epoch_{0};
  int64_t last_ros_ns_{0};
  rclcpp_action::Client<Nav>::SharedPtr nav_;
  rclcpp_action::Client<Through>::SharedPtr through_;
  rclcpp_action::Client<Follow>::SharedPtr follow_;
  rclcpp::Publisher<Authorization>::SharedPtr authorization_;
  rclcpp::Publisher<Task>::SharedPtr status_;
  rclcpp::Publisher<msg::TaskView>::SharedPtr view_;
  rclcpp::Publisher<msg::NavigationActivity>::SharedPtr navigation_activity_;
  std::string last_resume_block_;
  rclcpp::Subscription<msg::Readiness>::SharedPtr readiness_sub_;
  rclcpp::Subscription<msg::ControlLease>::SharedPtr lease_sub_;
  rclcpp::Subscription<Drive>::SharedPtr drive_sub_;
  rclcpp::Subscription<Arbiter>::SharedPtr arbiter_sub_;
  rclcpp::Service<Mutate>::SharedPtr mutate_server_;
  rclcpp::Service<Get>::SharedPtr get_server_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::unique_ptr<MapCoordinator> maps_;
  rclcpp::Service<srv::BeginMapJob>::SharedPtr map_server_;
  struct TeleopSession
  {
    std::string id, principal, lease_id;
    uint64_t lease_epoch{}, control_revision{}, authorization_epoch{}, sequence{};
    double linear{}, angular{};
    Clock::time_point deadline;
  };
  std::optional<TeleopSession> teleop_;
  std::optional<Input<Guard>> guard_;
  rclcpp::Subscription<Guard>::SharedPtr guard_sub_;
  rclcpp::Publisher<DirectCommand>::SharedPtr teleop_velocity_;
  rclcpp::Service<srv::Teleop>::SharedPtr teleop_server_;
  rclcpp::TimerBase::SharedPtr teleop_timer_;
  rclcpp::Publisher<Guard>::SharedPtr guard_publisher_;
  std::shared_ptr<tf2_ros::Buffer> guard_tf_;
  std::unique_ptr<tf2_ros::TransformListener> guard_listener_;
  nav_msgs::msg::OccupancyGrid::ConstSharedPtr guard_costmap_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr guard_costmap_sub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr guard_scan_sub_;
  Clock::time_point guard_costmap_received_{}, guard_scan_received_{};
  int64_t guard_scan_stamp_{};
};
}
