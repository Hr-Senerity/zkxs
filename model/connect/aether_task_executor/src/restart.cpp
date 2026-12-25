#include "aether_task_executor/node.hpp"
#include "aether_task_executor/business_processes.hpp"

#include <algorithm>
#include <cerrno>
#include <csignal>
#include <filesystem>
#include <fstream>

namespace aether_task_executor
{
namespace
{
std::string boot_id()
{
  std::string value;
  std::ifstream("/proc/sys/kernel/random/boot_id") >> value;
  return value.size() == 36 ? value : std::string{};
}

std::string pid_namespace()
{
  std::error_code error;
  return std::filesystem::read_symlink("/proc/self/ns/pid", error).string();
}
}

void TaskExecutor::record_navigation_owner()
{
  journal_.navigation_group = business_ ? business_->navigation_group() : 0;
  journal_.navigation_boot = business_ ? boot_id() : "";
  journal_.navigation_namespace = business_ ? pid_namespace() : "";
}

TaskExecutor::NavigationProof TaskExecutor::navigation_proof() const
{
  if (!business_) {return NavigationProof::unknown;}
  // The managed launch and all four servers belong to one POSIX process group.
  // Never interpret an empty *new* supervisor, a missing service or EPERM as exit.
  const auto boot = boot_id();
  if (boot.empty()) {return NavigationProof::unknown;}
  if (!journal_.navigation_boot.empty() && boot != journal_.navigation_boot) {
    return NavigationProof::exited;
  }
  if (journal_.navigation_group > 1 && !journal_.navigation_namespace.empty() &&
    journal_.navigation_namespace == pid_namespace())
  {
    if (kill(-journal_.navigation_group, 0) == -1) {
      return errno == ESRCH ? NavigationProof::exited : NavigationProof::unknown;
    }
    return NavigationProof::live_group;
  }
  // Legacy journal or a replaced container namespace. Require positive start
  // confirmation from the new managed launch, including lifecycle activation.
  return navigation_restarted_ ? NavigationProof::activated : NavigationProof::needs_start;
}

void TaskExecutor::monitor_restart()
{
  using Status = action_msgs::msg::GoalStatus;
  using Array = action_msgs::msg::GoalStatusArray;
  constexpr std::array names = {"navigate_to_pose", "navigate_through_poses", "follow_path",
    "compute_path_to_pose", "compute_path_through_poses", "backup", "wait"};
  for (size_t i = 0; i < names.size(); ++i) {
    auto & action = restart_actions_[i];
    action.subscription = create_subscription<Array>(
      std::string("/") + names[i] + "/_action/status", rclcpp::QoS(1).reliable().transient_local(),
      [this, &action](Array::ConstSharedPtr array, const rclcpp::MessageInfo & info) {
        const auto & gid = info.get_rmw_message_info().publisher_gid;
        // A replacement publisher or a truncated array cannot acknowledge an
        // old busy goal. Only the same publisher and UUID can report its result.
        std::ranges::copy(gid.data, action.publisher.begin());
        if (action.overflow) {return;}
        for (const auto & entry : array->status_list) {
          const auto & id = entry.goal_info.goal_id.uuid;
          if (entry.status == Status::STATUS_SUCCEEDED || entry.status == Status::STATUS_ABORTED ||
            entry.status == Status::STATUS_CANCELED)
          {
            const auto it = action.pending.find(action.publisher);
            if (it != action.pending.end()) {
              it->second.erase(id);
              if (it->second.empty()) {
                action.previous_group.erase(it->first);
                action.pending.erase(it);
              }
            }
          } else {
            if (action.pending.size() >= 16 || action.pending[action.publisher].size() >= 512) {
              action.overflow = true;
              return;
            }
            action.pending[action.publisher].insert(id);
            if (navigation_proof() == NavigationProof::live_group) {
              action.previous_group.insert(action.publisher);
            }
          }
        }
        const auto stamp = info.get_rmw_message_info().source_timestamp;
        const auto age = rclcpp::Clock(RCL_SYSTEM_TIME).now().nanoseconds() - stamp;
        // A retained busy sample must veto recovery. An old retained idle
        // sample is not a new report of termination.
        action.received = stamp > 0 && age >= 0 ?
          Clock::now() - std::chrono::nanoseconds(age) : Clock::time_point{};
      });
  }
}

bool TaskExecutor::actions_finished()
{
  const auto proof = navigation_proof();
  const bool activated = business_ && navigation_restarted_ && business_->navigation_group() > 1;
  bool complete = true;
  for (auto & action : restart_actions_) {
    const auto endpoints = get_publishers_info_by_topic(action.subscription->get_topic_name());
    if (action.overflow || endpoints.size() > 1) {return false;}
    for (const auto & [gid, pending] : action.pending) {
      if (proof != NavigationProof::exited || !action.previous_group.contains(gid) ||
        (!endpoints.empty() && endpoints.front().endpoint_gid() == gid))
      {
        return false;
      }
    }
    if (endpoints.empty() && proof == NavigationProof::exited && !activated) {continue;}
    if (endpoints.empty() || action.subscription->get_publisher_count() != 1) {
      complete = false;
      action.matched_new_server.reset();
      continue;
    }
    const auto & gid = endpoints.front().endpoint_gid();
    if (activated && (proof == NavigationProof::activated || proof == NavigationProof::exited)) {
      // A newly launched, positively activated Nav2 has no status history
      // until its first goal. Require every endpoint to match across callbacks
      // and re-check a subsequent standstill sample after matching.
      if (action.matched_new_server != gid) {
        action.matched_new_server = gid;
        restart_zero_ns_ = stamp_ns(arbiter_->message.stamp);
        complete = false;
      }
    } else if (Clock::now() - action.received >= drive_timeout_ ||
      gid != action.publisher)
    {
      complete = false;
    }
  }
  if (!complete && proof == NavigationProof::needs_start && !navigation_restarted_) {
    restart_wait_ = "WAITING_FOR_PROGRAM_START";
  }
  return complete;
}

bool TaskExecutor::restart_locked() const
{
  return accepted_arbiter(restart_epoch_) && stamp_ns(arbiter_->message.stamp) > restart_sent_ns_ &&
         arbiter_->message.health_fresh;
}

void TaskExecutor::recover_interrupted()
{
  restart_wait_ = "WAITING_FOR_ARBITER_LOCK";
  if (!fresh(arbiter_, drive_timeout_)) {
    restart_zero_ns_ = 0;
    return;
  }
  const auto & a = arbiter_->message;
  if (!restart_epoch_ || a.lease_epoch > restart_epoch_ ||
    (a.lease_epoch == restart_epoch_ && a.source != Authorization::NONE))
  {
    restart_zero_ns_ = 0;
    restart_epoch_ = allocate_epoch();
    if (!restart_epoch_) {return;}
    highest_epoch_ = restart_epoch_;
    restart_sent_ns_ = now().nanoseconds();
  }
  authorize(restart_epoch_, Authorization::NONE);
  if (!restart_locked()) {
    restart_zero_ns_ = 0;
    if (!a.health_fresh) {restart_wait_ = "WAITING_FOR_DRIVE_FEEDBACK";}
    return;
  }
  if (!restart_zero_ns_) {restart_zero_ns_ = stamp_ns(a.stamp);}
  if (storage_failed_) {return;}

  restart_wait_ = "WAITING_FOR_DRIVE_FEEDBACK";
  if (!fresh(drive_, drive_timeout_) || !drive_->message.healthy) {return;}
  const auto & d = drive_->message;
  if (!d.board_feedback || !d.board_online || !d.state_fresh || !d.standstill_valid ||
    !d.mode_valid || d.chassis_fault || d.automatic_mode == d.parking_mode) {return;}
  restart_wait_ = "ESTOP_ACTIVE";
  if (estop() || a.estop_active) {return;}
  restart_wait_ = "WAITING_FOR_STANDSTILL";
  if (!stopped() || !a.standstill_confirmed || stamp_ns(d.stamp) <= restart_zero_ns_) {return;}

  restart_wait_ = "WAITING_FOR_GOAL_TERMINATION";
  if (programs_->busy()) {return;}
  if (!actions_finished()) {return;}

  const auto previous = task();
  transition(Task::FAILED, "INTERRUPTED_BY_RESTART", false);
  if (!save()) {
    task() = previous;
    publish();
    return;
  }
  recovery_required_ = false;
  for (auto & action : restart_actions_) {action.subscription.reset();}
  publish();
}
}
