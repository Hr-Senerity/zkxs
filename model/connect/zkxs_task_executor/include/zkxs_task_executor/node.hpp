#pragma once

#include <array>
#include <chrono>
#include <action_msgs/msg/goal_status_array.hpp>
#include <optional>
#include <set>
#include <variant>

#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "nav2_msgs/action/navigate_through_poses.hpp"
#include "nav2_msgs/action/follow_path.hpp"
#include "nav2_msgs/action/compute_path_to_pose.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "tf2_ros/buffer.hpp"
#include "tf2_ros/transform_listener.hpp"
#include "zkxs_task_executor/journal.hpp"
#include "zkxs_task_executor/map_coordinator.hpp"
#include "zkxs_task_executor/msg/control_lease.hpp"
#include "zkxs_task_executor/msg/readiness.hpp"
#include "zkxs_task_executor/msg/task_view.hpp"
#include "zkxs_task_executor/msg/navigation_activity.hpp"
#include "zkxs_task_executor/msg/vision_command.hpp"
#include "zkxs_task_executor/msg/vision_endpoint.hpp"
#include "zkxs_task_executor/msg/vision_view.hpp"
#include "zkxs_task_executor/srv/get_task.hpp"
#include "zkxs_task_executor/srv/begin_map_job.hpp"
#include "zkxs_task_executor/srv/teleop.hpp"
#include "zkxs_task_executor/srv/fleet_follow.hpp"
#include "zkxs_task_executor/srv/program_action.hpp"
#include "zkxs_task_executor/srv/set_vision.hpp"
#include "zkxs_velocity_arbiter/msg/arbiter_status.hpp"
#include "zkxs_velocity_arbiter/msg/authorized_twist.hpp"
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
  void configure_vision();
  void configure_follow_path();
  void configure_fleet_follow();
  void configure_program();

private:
  using Nav = nav2_msgs::action::NavigateToPose;
  using GoalHandle = rclcpp_action::ClientGoalHandle<Nav>;
  using Through = nav2_msgs::action::NavigateThroughPoses;
  using ThroughHandle = rclcpp_action::ClientGoalHandle<Through>;
  using Plan = nav2_msgs::action::ComputePathToPose;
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
  using DirectCommand = zkxs_velocity_arbiter::msg::AuthorizedTwist;
  using Clock = std::chrono::steady_clock;
  using Millis = std::chrono::milliseconds;

  template<class Message>
  struct Input
  {
    Message message;
    Clock::time_point received;
  };

  enum class RouteLeg {CheckStart, Entry, Original, Bypass};
  struct RouteState
  {
    RouteLeg leg{RouteLeg::CheckStart};
    msg::ControlLease owner;
    bool planning{}, bypass_used{};
    uint16_t segment{};
    double fraction{};
    // Remaining arc-length credit for the original route, never the connector.
    double credit{0.04}, anchor_x{}, anchor_y{};
    bool anchored{};
    geometry_msgs::msg::PoseStamped target;
    nav_msgs::msg::Path connector;
    Clock::time_point requested{};
  };

  struct Attempt
  {
    Clock::time_point started{Clock::now()}, sent_at{}, granted_at{}, stopped_at{}, cancel_at{};
    int64_t last_feedback_ns{-1}, zero_confirm_ns{0};
    ActiveGoal goal;
    RouteState route;
    uint64_t action_serial{};
    std::size_t first_goal{};
    uint64_t grant{0}, revoke{0};
    uint64_t continue_generation{0};
    uint64_t soft_generation{};
    msg::ControlLease stopped_lease;
    msg::ControlLease goal_owner;
    unsigned goal_rechecks{0};
    Clock::time_point soft_until{};
    bool short_stop{false};
    bool sent{false}, settled{false};
    uint8_t stop_result{0};
    const char * stop_reason{nullptr};
  };

  Millis duration(const char * name, int64_t fallback, int64_t maximum);
  void tick();
  void confirm_path_progress();
  void tick_teleop();
  void stop_teleop();
  void tick_vision();
  void stop_vision(const char * reason);
  void vision_request(const srv::SetVision::Request & request, srv::SetVision::Response & response);
  const char * vision_safety_error() const;
  bool vision_matches_lease(const srv::SetVision::Request & request) const;
  void command_vision(uint32_t id);
  void publish_vision();
  const char * teleop_request(const srv::Teleop::Request & request);
  void mutate(const Mutate::Request & req, Mutate::Response & out,
    const Fleet::Request * fleet = nullptr);
  void fleet_request(const Fleet::Request & req, Fleet::Response & out);
  const char * follow_guard_error() const;
  static std::optional<Clock::time_point> reference_deadline(const Fleet::Request & req);
  void publish_follow_goal();
  void get(const Get::Request & req, Get::Response & out) const;
  void dispatch(Attempt & execution);
  bool route_authorized() const;
  bool prepare_route(Attempt & execution);
  bool route_position(double & x, double & y) const;
  bool select_rejoin(RouteState & route);
  void plan_connector(RouteState & route);
  void switch_route_leg(Attempt & execution);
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
  bool short_context() const;
  uint64_t last_eligible_{};
  const char * continue_error(const Task & selected) const;
  void advance_stop();
  bool same_goal_owner() const;
  void recheck_occupied_goal(Attempt & execution);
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
  void monitor_restart();
  void record_navigation_owner();
  enum class NavigationProof {unknown, live_group, exited, needs_start, activated};
  NavigationProof navigation_proof() const;
  bool actions_finished();
  void recover_interrupted();
  struct ActionEvidence
  {
    rclcpp::Subscription<action_msgs::msg::GoalStatusArray>::SharedPtr subscription;
    Clock::time_point received{};
    using Gid = std::array<uint8_t, RMW_GID_STORAGE_SIZE>;
    using GoalId = std::array<uint8_t, 16>;
    Gid publisher{};
    std::optional<Gid> matched_new_server;
    std::map<Gid, std::set<GoalId>> pending;
    std::set<Gid> previous_group;
    bool overflow{false};
  };
  std::array<ActionEvidence, 7> restart_actions_{};
  const char * restart_wait_{"WAITING_FOR_GOAL_TERMINATION"};
  uint64_t restart_epoch_{};
  int64_t restart_zero_ns_{}, restart_sent_ns_{};
  bool navigation_restarted_{false};
  bool restart_locked() const;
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
  rclcpp_action::Client<Plan>::SharedPtr route_planner_;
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
    double linear{}, angular{}, lateral{};
    uint64_t driver{};
    Clock::time_point deadline;
  };
  std::optional<TeleopSession> teleop_;
  enum class VisionPhase {STOPPING, WAITING_STANDSTILL, STARTING, RUNNING};
  struct VisionSession
  {
    srv::SetVision::Request owner;
    uint32_t current{}, target{};
    uint64_t grant{}, revoke{};
    int64_t zero_stamp{};
    VisionPhase phase{VisionPhase::STOPPING};
    std::string endpoint_id;
    Clock::time_point deadline;
  };
  std::optional<VisionSession> vision_;
  std::optional<Input<msg::VisionEndpoint>> vision_endpoint_;
  msg::VisionCommand vision_command_;
  msg::VisionView vision_view_;
  std::optional<srv::SetVision::Request> last_vision_request_;
  srv::SetVision::Response last_vision_response_;
  rclcpp::Publisher<msg::VisionCommand>::SharedPtr vision_command_publisher_;
  rclcpp::Publisher<msg::VisionView>::SharedPtr vision_view_publisher_;
  rclcpp::Subscription<msg::VisionEndpoint>::SharedPtr vision_endpoint_sub_;
  rclcpp::Service<srv::SetVision>::SharedPtr vision_server_;
  rclcpp::Publisher<DirectCommand>::SharedPtr teleop_velocity_;
  rclcpp::Service<srv::Teleop>::SharedPtr teleop_server_;
  rclcpp::TimerBase::SharedPtr teleop_timer_;
  std::shared_ptr<tf2_ros::Buffer> path_tf_;
  std::unique_ptr<tf2_ros::TransformListener> path_tf_listener_;
};
}
