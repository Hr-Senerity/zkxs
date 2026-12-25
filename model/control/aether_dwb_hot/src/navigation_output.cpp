#include "aether_dwb_hot/navigation_output.hpp"
#include "aether_dwb_hot/navigation_gate.hpp"

#include <algorithm>
#include <array>
#include <map>
#include <utility>
#include <action_msgs/msg/goal_status_array.hpp>
#include <aether_velocity_arbiter/msg/drive_safety.hpp>

namespace aether_dwb_hot
{
namespace
{
using namespace std::chrono_literals;
using Node = rclcpp_lifecycle::LifecycleNode;
using Twist = geometry_msgs::msg::TwistStamped;
using Status = action_msgs::msg::GoalStatusArray;
using Drive = aether_velocity_arbiter::msg::DriveSafety;
using Phase = NavigationGate::Phase;
using Output = NavigationGate::Output;
using Tick = NavigationGate::Tick;

Tick steady()
{
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::steady_clock::now().time_since_epoch()).count();
}

Tick stamp(const builtin_interfaces::msg::Time & t)
{
  return t.sec < 0 || t.nanosec >= 1000000000 ? 0 : t.sec * 1000000000LL + t.nanosec;
}

class Outlet final : public NavigationOutput, public std::enable_shared_from_this<Outlet>
{
public:
  static constexpr size_t action_count = 5;

  void setup(Node & node, bool allow_arc)
  {
    graph_ = node.get_node_graph_interface();
    clock_ = node.get_clock();
    if (allow_arc) {arc_ = arcSample(node.shared_from_this());}
    const auto latest = rclcpp::QoS(1).reliable();
    publisher_ = node.create_publisher<Twist>("/navigation/cmd_vel", latest);
    auto weak = weak_from_this();
    drive_ = node.create_subscription<Drive>("/control/drive_safety", rclcpp::QoS(10).reliable(),
      [weak](Drive::ConstSharedPtr msg) {
        if (auto self = weak.lock()) {self->wheels(*msg);}
      });
    constexpr std::array actions = {"follow_path", "backup", "wait",
      "compute_path_to_pose", "compute_path_through_poses"};
    static_assert(actions.size() == action_count);
    for (size_t i = 0; i < actions.size(); ++i) {
      actions_[i] = node.create_subscription<Status>(
        std::string("/") + actions[i] + "/_action/status", rclcpp::QoS(1).reliable().transient_local(),
        [weak, i](Status::ConstSharedPtr msg) {
          if (auto self = weak.lock()) {self->observe(i, *msg);}
        });
    }
    auto lane = [&](const char * name, Phase phase) {
        return node.create_subscription<Twist>(name, rclcpp::QoS(1).best_effort(),
          [weak, phase](Twist::ConstSharedPtr msg, const rclcpp::MessageInfo & info) {
            if (auto self = weak.lock()) {
              self->process(phase, msg.get(), &info.get_rmw_message_info().publisher_gid);
            }
          });
      };
    controller_ = lane("/navigation/internal/controller", Phase::follow);
    behavior_ = lane("/navigation/internal/behavior", Phase::backup);
    timer_ = node.create_wall_timer(10ms, [weak] {
        if (auto self = weak.lock()) {self->process(Phase::idle, nullptr);}
      });
  }

  void activate() override
  {
    std::lock_guard lock(mutex_);
    publisher_->on_activate();
    enabled_ = true;
    gate_.reset(clock_->now().nanoseconds());
    fault_at_ = last_active_ = wheel_stamp_ = 0;
  }

  void deactivate() override
  {
    std::lock_guard lock(mutex_);
    if (enabled_) {zero();}
    enabled_ = false;
    active_.fill(0);
    hold_gid_.reset();
    publisher_->on_deactivate();
  }

private:
  void zero()
  {
    Twist out;
    out.header.frame_id = "base_link";
    out.header.stamp = clock_->now();
    publisher_->publish(out);
  }

  void wheels(const Drive & d)
  {
    std::lock_guard lock(mutex_);
    const auto t = stamp(d.stamp);
    const auto ros = clock_->now().nanoseconds();
    if (!enabled_ || t <= wheel_stamp_ || t > ros || ros - t >= 250000000) {return;}
    wheel_stamp_ = t;
    gate_.feedback(steady(), t, d.board_feedback && d.board_online && d.state_fresh &&
      d.standstill_valid && d.standstill);
  }

  void observe(size_t index, const Status & data)
  {
    std::lock_guard lock(mutex_);
    Tick newest = 0;
    for (const auto & item : data.status_list) {
      if (item.status == action_msgs::msg::GoalStatus::STATUS_EXECUTING) {
        newest = std::max(newest, stamp(item.goal_info.stamp));
      }
    }
    // Do not re-enter a finished action on a delayed/retained status.
    if (newest > retired_[index] && newest > active_[index]) {
      retired_[index] = std::max(retired_[index], active_[index]);
      active_[index] = newest;
    } else if (!newest) {
      retired_[index] = std::max(retired_[index], active_[index]);
      active_[index] = 0;
    }
  }

  Phase phase(Tick ros)
  {
    bool waiting = false;
    for (size_t i = 0; i < active_.size(); ++i) {
      if (!active_[i]) {continue;}
      if (actions_[i]->get_publisher_count() != 1 || active_[i] > ros) {return Phase::conflict;}
      if (i >= 2 && ros - active_[i] < 6000000000LL) {waiting = true;}
    }
    if ((active_[0] && active_[1]) || (active_[2] && (active_[0] || active_[1]))) {
      return Phase::conflict;
    }
    // A concurrent planner request must never mask lost FollowPath commands.
    if (active_[0]) {return Phase::follow;}
    if (active_[1]) {return Phase::backup;}
    return waiting ? Phase::waiting : Phase::idle;
  }

  bool checked(const Twist & input)
  {
    if (!arc_ || input.twist.linear.x >= 0) {return false;}
    std::lock_guard lock(arc_->mutex);
    auto ticket = std::exchange(arc_->checked, std::nullopt);
    // ControllerServer overwrites the header after the plugin returns.
    if (!ticket || ticket->twist != input.twist) {return false;}
    const auto delta = stamp(input.header.stamp) - stamp(ticket->header.stamp);
    return delta >= 0 && delta < 200000000 && stamp(ticket->header.stamp) >= active_[0];
  }

  bool routeHold(const rmw_gid_t & gid)
  {
    if (hold_gid_ && std::equal(hold_gid_->begin(), hold_gid_->end(), gid.data)) {
      return true;
    }
    for (const auto & pub : graph_->get_publishers_info_by_topic("/navigation/internal/behavior")) {
      const auto & id = pub.endpoint_gid();
      if (std::equal(id.begin(), id.end(), gid.data) &&
        (pub.node_name() == "bt_navigator_navigate_to_pose_rclcpp_node" ||
        pub.node_name() == "bt_navigator_navigate_through_poses_rclcpp_node"))
      {
        hold_gid_ = id;
        return true;
      }
    }
    return false;
  }

  void process(Phase lane, const Twist * input, const rmw_gid_t * gid = nullptr)
  {
    std::lock_guard lock(mutex_);
    if (!enabled_) {return;}
    const auto now = steady(), ros = clock_->now().nanoseconds();
    auto current = phase(ros);
    const bool idle = current == Phase::idle;
    // A BT pulse is evidence for this sample only. A late BehaviorServer
    // stop or a retained action must not refresh an inactive navigation.
    if (current == Phase::idle && arc_ && lane == Phase::backup && input && gid &&
      input->header.frame_id == "base_link" && input->twist == geometry_msgs::msg::Twist{} &&
      routeHold(*gid) && gate_.freshPulse(ros, stamp(input->header.stamp)))
    {
      current = Phase::waiting;
    }
    if (fault_at_) {
      // A fault cannot clear on a transient conflict resolving, or via a
      // stream of new BT pulses. Require a quiet stop or a new motion action.
      if (idle && current == Phase::waiting) {last_active_ = now;}
      if (current == Phase::conflict || !gate_.settled(now) || now - last_active_ < 250000000 ||
        std::any_of(active_.begin(), active_.end(), [&](Tick t) {return t && t <= fault_at_;}))
      {
        return;
      }
      gate_.reset(ros);
      fault_at_ = last_active_ = 0;
    }
    if (current != Phase::idle) {
      last_active_ = now;
    } else if (last_active_ && now - last_active_ >= 250000000 && gate_.settled(now)) {
      // End the stop budget only after a real quiet gap, never in between
      // consecutive TrackRoute pulses or short planning actions.
      gate_.reset(ros);
      last_active_ = 0;
    }
    auto action = gate_.phase(current, now, ros);
    if (action == Output::ignore && input) {
      const auto t = stamp(input->header.stamp);
      if (t < active_[lane == Phase::follow ? 0 : 1]) {return;}
      const auto & v = input->twist;
      if ((!input->header.frame_id.empty() && input->header.frame_id != "base_link") ||
        v.linear.z != 0 || v.angular.x != 0 || v.angular.y != 0)
      {
        action = gate_.fail();
      } else {
        action = gate_.command(lane, now, ros, t, v.linear.x, v.linear.y, v.angular.z,
          lane == Phase::follow && checked(*input));
      }
    }
    if (action == Output::forward) {
      auto out = *input;
      out.header.frame_id = "base_link";
      publisher_->publish(out);
    } else if (action == Output::zero || action == Output::fault) {
      zero();
      if (action == Output::fault) {
        last_active_ = now;
        fault_at_ = ros;
        gate_.beginStop(now, ros);
        RCLCPP_ERROR(rclcpp::get_logger("navigation_output"), "Navigation output fault; waiting for action exit and standstill");
      }
    }
  }

  std::mutex mutex_;
  bool enabled_{};
  Tick wheel_stamp_{}, fault_at_{}, last_active_{};
  std::array<Tick, action_count> active_{}, retired_{};
  NavigationGate gate_;
  std::optional<std::array<uint8_t, RMW_GID_STORAGE_SIZE>> hold_gid_;
  std::shared_ptr<ArcSample> arc_;
  rclcpp::node_interfaces::NodeGraphInterface::SharedPtr graph_;
  rclcpp::Clock::SharedPtr clock_;
  rclcpp_lifecycle::LifecyclePublisher<Twist>::SharedPtr publisher_;
  rclcpp::Subscription<Drive>::SharedPtr drive_;
  std::array<rclcpp::Subscription<Status>::SharedPtr, action_count> actions_;
  rclcpp::Subscription<Twist>::SharedPtr controller_, behavior_;
  rclcpp::TimerBase::SharedPtr timer_;
};
}

std::shared_ptr<ArcSample> arcSample(const Node::SharedPtr & node)
{
  using Key = Node::WeakPtr;
  static std::map<Key, std::weak_ptr<ArcSample>, std::owner_less<Key>> samples;
  static std::mutex mutex;
  std::lock_guard lock(mutex);
  std::erase_if(samples, [](const auto & p) {return p.second.expired();});
  auto & entry = samples[node];
  if (auto existing = entry.lock()) {return existing;}
  auto sample = std::make_shared<ArcSample>();
  entry = sample;
  return sample;
}

std::shared_ptr<NavigationOutput> NavigationOutput::configure(const Node::SharedPtr & node, bool arc)
{
  auto result = std::make_shared<Outlet>();
  result->setup(*node, arc);
  return result;
}
}
