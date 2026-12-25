#include "aether_dwb_hot/hot_dwb.hpp"
#include "aether_dwb_hot/hot_checkers.hpp"
#include "aether_dwb_hot/translation_first.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>
#include <stdexcept>
#include <utility>

#include <dwb_core/exceptions.hpp>
#include <nav_2d_utils/conversions.hpp>
#include <nav_2d_utils/tf_help.hpp>
#include <nav2_core/controller_exceptions.hpp>
#include <pluginlib/class_list_macros.hpp>

namespace aether_dwb_hot
{
namespace
{

constexpr double kSamePosition = 1e-4;
constexpr double kPivotPositionTolerance = 0.075;
constexpr double kPivotEnterAngle = 0.25;
constexpr double kPivotExitAngle = 0.16;
constexpr double kPivotScoringHorizon = 1.0;
constexpr auto kPivotReverseHold = std::chrono::milliseconds(1500);
constexpr auto kPivotStateGap = std::chrono::milliseconds(500);
constexpr double kFullTurn = 2.0 * std::numbers::pi;
// 5 mm 的规划采样余量只允许小幅跟踪误差，特别是长约 40 cm 的车体半对角线。
constexpr double kPhasePositionTolerance = 0.006;
constexpr double kPhaseYawTolerance = 0.010;
constexpr double kPhaseStoppedSpeed = 0.015;
constexpr double kPhaseStoppedYawRate = 0.055;
constexpr auto kResumeConfirm = std::chrono::milliseconds(600);
constexpr auto kResumeScanAge = std::chrono::milliseconds(450);
constexpr auto kResumeFutureTolerance = std::chrono::milliseconds(25);
constexpr double kResumeArcThreshold = 0.10;

double obstacleBias(const dwb_msgs::msg::TrajectoryScore & score)
{
  double cost = 0.0;
  for (const auto & critic : score.scores) {
    if (critic.name == "BaseObstacle" || critic.name == "ObstacleFootprint") {
      cost += critic.scale * critic.raw_score;
    }
  }
  // 在同样能跟踪该动作的轨迹中优先低障碍代价，全程碰撞否决独立生效。
  return 0.025 * cost / (1.0 + cost);
}

bool valid_scale(const rclcpp::Parameter & parameter)
{
  if (parameter.get_type() != rclcpp::ParameterType::PARAMETER_DOUBLE ||
    !std::isfinite(parameter.as_double()))
  {
    return false;
  }
  const auto & key = parameter.get_name();
  const bool collision = key.ends_with(".BaseObstacle.scale") ||
    key.ends_with(".ObstacleFootprint.scale");
  return collision ? parameter.as_double() >= 0.02 : parameter.as_double() >= 0.0;
}

}  // namespace

void HotDwbLocalPlanner::configure(
  const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent, std::string name,
  std::shared_ptr<tf2_ros::Buffer> tf,
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap)
{
  DWBLocalPlanner::configure(parent, name, std::move(tf), std::move(costmap));
  maneuver_gate_ = maneuverGate(costmap_ros_);
  const auto node = parent.lock();
  node->get_parameter_or(name + ".trans_stopped_velocity", trans_stopped_velocity_, 0.05);
  configureGuard(node, name);
  trackCriticScales(node, name);
}

void ControllerGuard::configureGuard(
  const rclcpp_lifecycle::LifecycleNode::SharedPtr & node, const std::string & name, bool allow_arc)
{
  // Only the main controller owns the shared outlet, even when scan guarding is disabled.
  if (name == "FollowPath") {output_ = NavigationOutput::configure(node, allow_arc);}
  guard_clock_ = node->get_clock();
  const auto resume_parameter = name + ".obstacle_resume_scan_topic";
  if (!node->has_parameter(resume_parameter)) {
    node->declare_parameter(resume_parameter, "");
  }
  const auto resume_topic = node->get_parameter(resume_parameter).as_string();
  if (!resume_topic.empty()) {
    recovery_scan_ = node->create_subscription<sensor_msgs::msg::PointCloud2>(
      resume_topic, rclcpp::SensorDataQoS().keep_last(1),
      [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr cloud) {
        const auto & stamp = cloud->header.stamp;
        if (cloud->header.frame_id.empty() || cloud->width == 0 || cloud->height == 0 ||
          cloud->data.empty() || stamp.sec < 0 || stamp.nanosec >= 1000000000U ||
          (stamp.sec == 0 && stamp.nanosec == 0))
        {
          return;
        }
        const auto stamp_ns = rclcpp::Time(stamp).nanoseconds();
        const std::lock_guard lock(recovery_scan_mutex_);
        if (!recovery_observation_ || recovery_observation_->stamp_ns != stamp_ns) {
          recovery_observation_ = RecoveryObservation{stamp_ns, PivotClock::now()};
        }
      });
  }
}

void ControllerGuard::cleanupGuard()
{
  output_.reset();
  recovery_scan_.reset();
  {
    const std::lock_guard lock(recovery_scan_mutex_);
    recovery_observation_.reset();
  }
  observation_.reset();
  guard_clock_.reset();
  resetGuard();
}

void ControllerGuard::checkScan()
{
  observation_.reset();
  if (recovery_scan_ && obstacle_resume_.blocked()) {
    {
      const std::lock_guard lock(recovery_scan_mutex_);
      observation_ = recovery_observation_;
    }
    if (obstacle_resume_.scanTimedOut(observation_, PivotClock::now(), guard_clock_->now().nanoseconds())) {
      // A sensor outage must not be interpreted as a geometric obstruction by recovery.
      throw nav2_core::ControllerTimedOut("Obstacle clearance scan timed out");
    }
  }
}

void ControllerGuard::checkResume(const nav_2d_msgs::msg::Twist2D & command,
  const nav_2d_msgs::msg::Twist2D & velocity)
{
  if (recovery_scan_ && !obstacle_resume_.ready(
      command, velocity, observation_, PivotClock::now(), guard_clock_->now().nanoseconds()))
  {
    // Nav2 publishes zero while its existing controller patience counts down.
    throw nav2_core::NoValidControl("Waiting for a stable obstacle clearance before resuming");
  }
}

void ControllerGuard::ObstacleResume::block(PivotClock::time_point now)
{
  blocked_at_ = blocked_at_.value_or(now);
  last_invalid_ = now;
  confirmation_.reset();
}

bool ControllerGuard::ObstacleResume::fresh(
  const RecoveryObservation & observation, PivotClock::time_point now, std::int64_t ros_now_ns)
{
  const auto age = std::chrono::nanoseconds(ros_now_ns - observation.stamp_ns);
  return observation.received <= now && now - observation.received < kResumeScanAge &&
         ros_now_ns > 0 && age >= -kResumeFutureTolerance && age < kResumeScanAge;
}

bool ControllerGuard::ObstacleResume::scanTimedOut(
  const std::optional<RecoveryObservation> & observation, PivotClock::time_point now,
  std::int64_t ros_now_ns) const
{
  return blocked_at_ && now - *blocked_at_ >= kResumeScanAge &&
         (!observation || !fresh(*observation, now, ros_now_ns));
}

bool ControllerGuard::ObstacleResume::ready(
  const nav_2d_msgs::msg::Twist2D & command, const nav_2d_msgs::msg::Twist2D & measured,
  const std::optional<RecoveryObservation> & observation, PivotClock::time_point now,
  std::int64_t ros_now_ns)
{
  if (!blocked_at_) {
    return true;
  }

  constexpr auto scan_age_ns =
    std::chrono::duration_cast<std::chrono::nanoseconds>(kResumeScanAge).count();
  if (!observation || observation->received <= last_invalid_ ||
    !fresh(*observation, now, ros_now_ns) ||
    !(std::hypot(measured.x, measured.y) <= kPhaseStoppedSpeed) ||
    !(std::abs(measured.theta) <= kPhaseStoppedYawRate) ||
    !std::isfinite(command.x) || !std::isfinite(command.theta) || command.y != 0.0)
  {
    confirmation_.reset();
    return false;
  }

  const auto sign = [](double value, double epsilon) {
      return static_cast<int>(value > epsilon) - static_cast<int>(value < -epsilon);
    };
  const int linear = sign(command.x, 0.0);
  const int turn = sign(command.theta, linear == 0 ? 0.0 : kResumeArcThreshold);
  if (linear == 0 && turn == 0) {
    confirmation_.reset();
    return false;
  }

  const auto stamp = observation->stamp_ns;
  if (!confirmation_ || confirmation_->linear != linear || confirmation_->turn != turn ||
    stamp < confirmation_->latest_stamp_ns || stamp - confirmation_->latest_stamp_ns >= scan_age_ns)
  {
    confirmation_ = Confirmation{linear, turn, now, stamp, stamp};
    return false;
  }
  if (stamp == confirmation_->latest_stamp_ns) {
    return false;
  }
  confirmation_->latest_stamp_ns = stamp;
  if (now - confirmation_->began < kResumeConfirm ||
    std::chrono::nanoseconds(stamp - confirmation_->first_stamp_ns) < kResumeConfirm)
  {
    return false;
  }

  blocked_at_.reset();
  confirmation_.reset();
  return true;
}

void HotDwbLocalPlanner::trackCriticScales(
  const rclcpp_lifecycle::LifecycleNode::SharedPtr & node, const std::string & name)
{
  keys_.clear();
  scales_.clear();
  for (const auto & critic : critics_) {
    const auto key = name + "." + critic->getName() + ".scale";
    const auto parameter = node->get_parameter(key);
    if (!valid_scale(parameter)) {
      throw std::invalid_argument(key + " is invalid; collision scales must be at least 0.02");
    }
    keys_.push_back(key);
    scales_.push_back(parameter.as_double());
  }
  validate_ = node->add_on_set_parameters_callback([this](const auto & parameters) {
    rcl_interfaces::msg::SetParametersResult result;
    result.successful = true;
    for (const auto & parameter : parameters) {
      if (std::find(keys_.begin(), keys_.end(), parameter.get_name()) != keys_.end() &&
        !valid_scale(parameter))
      {
        result.successful = false;
        result.reason = parameter.get_name() + " is invalid; collision scales must be at least 0.02";
        break;
      }
    }
    return result;
  });
  commit_ = node->add_post_set_parameters_callback([this](const auto & parameters) {
    const std::lock_guard<std::mutex> guard(scales_mutex_);
    for (const auto & parameter : parameters) {
      const auto key = std::find(keys_.begin(), keys_.end(), parameter.get_name());
      if (key != keys_.end()) {
        scales_[static_cast<std::size_t>(key - keys_.begin())] = parameter.as_double();
      }
    }
  });
}

void HotDwbLocalPlanner::cleanup()
{
  cleanupGuard();
  reset();
  pivot_target_.reset();
  pivot_error_ = 0.0;
  pivot_direction_ = 0;
  pivot_reverse_since_.reset();
  pivot_sample_at_.reset();
  braking_for_pivot_ = false;
  terminal_alignment_ = false;
  reset_terminal_oscillation_ = false;
  goal_tolerances_.reset();
  commit_.reset();
  validate_.reset();
  DWBLocalPlanner::cleanup();
}

void HotDwbLocalPlanner::reset()
{
  pivot_target_.reset();
  pivot_direction_ = 0;
  pivot_error_ = 0.0;
  pivot_sample_at_.reset();
  pivot_reverse_since_.reset();
  braking_for_pivot_ = false;
  terminal_alignment_ = false;
  reset_terminal_oscillation_ = false;
  resetGuard();
  maneuver_path_ = nav_2d_msgs::msg::Path2D{};
  phases_.clear();
  phase_index_ = 0;
  phase_stop_ = false;
  drive_target_.reset();
  if (maneuver_gate_) {
    maneuver_gate_->store(false);
  }
  DWBLocalPlanner::reset();
}

std::vector<HotDwbLocalPlanner::Phase> HotDwbLocalPlanner::maneuverPhases(
  const nav_2d_msgs::msg::Path2D & path)
{
  std::vector<Phase> phases;
  double length = 0.0;
  unsigned int drives = 0;
  if (path.poses.empty() || std::hypot(path.poses.front().x - path.poses.back().x,
      path.poses.front().y - path.poses.back().y) > 2.00001)
  {
    return {};
  }
  // 只识别两段前向直线夹一个原地转向的短绕障路线。
  constexpr double max_rotation_step = 0.02501;
  constexpr double max_translation_step = 0.01001;
  for (std::size_t i = 1; i < path.poses.size(); ++i) {
    const auto & a = path.poses[i - 1];
    const auto & b = path.poses[i];
    const double dx = b.x - a.x, dy = b.y - a.y;
    const double distance = std::hypot(dx, dy);
    const double turn = std::abs(std::remainder(b.theta - a.theta, kFullTurn));
    if (!std::isfinite(distance) || !std::isfinite(turn)) {
      return {};
    }
    const auto kind = distance <= 1e-7 ? PhaseKind::Pivot : PhaseKind::Drive;
    if (kind == PhaseKind::Pivot) {
      if (turn <= 1e-7) {
        continue;
      }
      if (turn > max_rotation_step) {
        return {};
      }
    } else {
      length += distance;
      const double bearing_error = std::remainder(std::atan2(dy, dx) - b.theta, kFullTurn);
      if (distance > max_translation_step || turn > 1e-5 || std::abs(bearing_error) > 1e-5 ||
        length > 2.50001)
      {
        return {};
      }
    }
    if (phases.empty() || phases.back().kind != kind) {
      if (kind == PhaseKind::Drive && ++drives > 2) {
        return {};
      }
      phases.push_back({kind, i - 1, i});
    } else {
      phases.back().end = i;
    }
  }
  return drives == 2 ? phases : std::vector<Phase>{};
}

void HotDwbLocalPlanner::acceptManeuver(const nav_2d_msgs::msg::Path2D & path)
{
  const auto same_pose = [](const auto & a, const auto & b) {
      return std::hypot(a.x - b.x, a.y - b.y) < 1e-5 &&
             std::abs(std::remainder(a.theta - b.theta, kFullTurn)) < 1e-5;
    };
  auto next = maneuverPhases(path);
  // BT 重发相同路线时保持进度。重新规划到新的途径点时按新路线重新跟踪。
  bool same = !next.empty() && phases_.size() == next.size() &&
    maneuver_path_.header.frame_id == path.header.frame_id;
  for (std::size_t i = 0; same && i < next.size(); ++i) {
    const auto & a = maneuver_path_.poses[phases_[i].end];
    const auto & b = path.poses[next[i].end];
    same = next[i].kind == phases_[i].kind && same_pose(a, b);
  }
  if (!same) {
    phase_index_ = 0;
  }
  phases_ = std::move(next);
  phase_stop_ = false;
  drive_target_.reset();
  maneuver_path_ = phases_.empty() ? nav_2d_msgs::msg::Path2D{} : path;
  if (maneuver_gate_) {
    maneuver_gate_->store(phase_index_ < phases_.size());
  }
}

void HotDwbLocalPlanner::setPlan(const nav_msgs::msg::Path & path)
{
  DWBLocalPlanner::setPlan(path);
  if (std::dynamic_pointer_cast<TranslationFirstTrajectoryGenerator>(traj_generator_)) {
    acceptManeuver(global_plan_);
  } else {
    reset();
  }
}

const HotDwbLocalPlanner::Phase * HotDwbLocalPlanner::selectPhase(
  const geometry_msgs::msg::Pose2D & robot, const nav_2d_msgs::msg::Twist2D & velocity)
{
  drive_target_.reset();
  phase_stop_ = false;
  const bool stopped = std::hypot(velocity.x, velocity.y) <= kPhaseStoppedSpeed &&
    std::abs(velocity.theta) <= kPhaseStoppedYawRate;
  double position_tolerance = kPhasePositionTolerance;
  double yaw_tolerance = kPhaseYawTolerance;
  if (goal_tolerances_) {
    position_tolerance = std::min(position_tolerance, goal_tolerances_->position.x);
    yaw_tolerance = std::min(yaw_tolerance, std::abs(
        nav_2d_utils::poseToPose2D(*goal_tolerances_).theta));
  }
  while (phase_index_ < phases_.size()) {
    const auto & phase = phases_[phase_index_];
    const auto & end = maneuver_path_.poses[phase.end];
    const double distance = std::hypot(end.x - robot.x, end.y - robot.y);
    if (phase.kind == PhaseKind::Pivot && distance > kPivotPositionTolerance) {
      throw nav2_core::NoValidControl("Robot left the planned in-place pivot");
    }
    const double angle = std::remainder(end.theta - robot.theta, kFullTurn);
    const bool reached = phase.kind == PhaseKind::Drive ?
      distance <= position_tolerance : std::abs(angle) <= yaw_tolerance;
    if (!reached || !stopped) {
      // 到途径点先制动；实测平移、角速度都停稳后才进入下一阶段。
      phase_stop_ = reached || (phase.kind == PhaseKind::Pivot &&
        std::hypot(velocity.x, velocity.y) > kPhaseStoppedSpeed);
      return &phase;
    }
    ++phase_index_;
    for (const auto & critic : critics_) {
      if (critic->getName() == "Oscillation") {
        critic->reset();
      }
    }
  }
  phase_stop_ = true;
  if (maneuver_gate_) {
    maneuver_gate_->store(false);
  }
  return nullptr;
}

void HotDwbLocalPlanner::applyCriticScales()
{
  // Only the controller cycle changes critic objects. Updates commit to this
  // separate buffer, so an in-flight evaluation sees the same set of weights.
  const std::lock_guard<std::mutex> guard(scales_mutex_);
  for (std::size_t i = 0; i < scales_.size(); ++i) {
    critics_[i]->setScale(scales_[i]);
  }
}

geometry_msgs::msg::TwistStamped HotDwbLocalPlanner::computeVelocityCommands(
  const geometry_msgs::msg::PoseStamped & pose, const geometry_msgs::msg::Twist & velocity,
  nav2_core::GoalChecker * goal_checker)
{
  goal_tolerances_.reset();
  if (auto * checker = dynamic_cast<HotGoalChecker *>(goal_checker)) {
    geometry_msgs::msg::Pose pose_tolerance;
    geometry_msgs::msg::Twist velocity_tolerance;
    if (checker->getTolerances(pose_tolerance, velocity_tolerance)) {
      goal_tolerances_ = pose_tolerance;
    }
  }
  return DWBLocalPlanner::computeVelocityCommands(pose, velocity, goal_checker);
}

nav_2d_msgs::msg::Twist2DStamped HotDwbLocalPlanner::computeVelocityCommands(
  const nav_2d_msgs::msg::Pose2DStamped & pose,
  const nav_2d_msgs::msg::Twist2D & velocity,
  std::shared_ptr<dwb_msgs::msg::LocalPlanEvaluation> & results)
{
  applyCriticScales();
  measured_velocity_ = velocity;
  checkScan();
  nav_2d_msgs::msg::Twist2DStamped command;
  try {
    command = DWBLocalPlanner::computeVelocityCommands(pose, velocity, results);
  } catch (const nav2_core::NoValidControl &) {
    blocked();
    throw;
  }
  checkResume(command.velocity, velocity);
  return command;
}

nav_2d_msgs::msg::Path2D HotDwbLocalPlanner::transformGlobalPlan(
  const nav_2d_msgs::msg::Pose2DStamped & pose)
{
  if (!phases_.empty()) {
    nav_2d_msgs::msg::Pose2DStamped robot;
    if (!nav_2d_utils::transformPose(
        tf_, maneuver_path_.header.frame_id, pose, robot, transform_tolerance_))
    {
      throw nav2_core::ControllerTFError("Cannot locate robot on short maneuver");
    }
    const auto selected = selectPhase(robot.pose, measured_velocity_);
    const auto & phase = selected ? *selected : phases_.back();
    global_plan_.header = maneuver_path_.header;
    global_plan_.poses.assign(
      maneuver_path_.poses.begin() + phase.begin, maneuver_path_.poses.begin() + phase.end + 1);
    auto plan = DWBLocalPlanner::transformGlobalPlan(pose);
    nav_2d_msgs::msg::Pose2DStamped goal, local;
    goal.header = maneuver_path_.header;
    goal.pose = maneuver_path_.poses[phase.end];
    if (!nav_2d_utils::transformPose(tf_, pose.header.frame_id, goal, local, transform_tolerance_)) {
      throw nav2_core::ControllerTFError("Cannot transform short maneuver endpoint");
    }
    const bool pivot = phase.kind == PhaseKind::Pivot && !phase_stop_;
    updatePivot(pose, nav_2d_msgs::msg::Path2D{}, PivotClock::now(), pivot ?
      std::optional<TerminalHeading>{{local.pose.theta, 0.0}} : std::nullopt);
    if (phase.kind == PhaseKind::Drive && !phase_stop_) {
      drive_target_ = local.pose;
    }
    return plan;
  }
  auto plan = DWBLocalPlanner::transformGlobalPlan(pose);
  std::optional<TerminalHeading> terminal_heading;
  if (goal_tolerances_) {
    nav_2d_msgs::msg::Pose2DStamped goal, aligned_goal;
    goal.header = global_plan_.header;
    goal.pose = global_plan_.poses.back();
    if (nav_2d_utils::transformPose(
        tf_, pose.header.frame_id, goal, aligned_goal, transform_tolerance_) &&
      std::hypot(aligned_goal.pose.x - pose.pose.x, aligned_goal.pose.y - pose.pose.y) <=
      goal_tolerances_->position.x)
    {
      terminal_heading = TerminalHeading{
        aligned_goal.pose.theta, std::abs(nav_2d_utils::poseToPose2D(*goal_tolerances_).theta)};
    }
  }
  updatePivot(pose, plan, PivotClock::now(), terminal_heading);
  return plan;
}

void HotDwbLocalPlanner::updatePivot(
  const nav_2d_msgs::msg::Pose2DStamped & pose, const nav_2d_msgs::msg::Path2D & plan,
  PivotClock::time_point now, std::optional<TerminalHeading> terminal_heading)
{
  // 失去上一控制循环的连续性后，新任务独立决定起步方向。
  if (pivot_sample_at_ && now - *pivot_sample_at_ > kPivotStateGap) {
    pivot_target_.reset();
    pivot_direction_ = 0;
    pivot_reverse_since_.reset();
    braking_for_pivot_ = false;
    terminal_alignment_ = false;
  }
  // A short non-pivot sample breaks the pending reverse confirmation, but
  // does not erase the last turn direction. Never replay a previous command.
  const auto previous = pivot_target_;
  const auto previous_direction = pivot_direction_;
  const auto reverse_since = std::exchange(pivot_reverse_since_, std::nullopt);
  pivot_error_ = 0.0;
  const bool entering_terminal = !terminal_alignment_ && terminal_heading.has_value();
  terminal_alignment_ = terminal_heading.has_value();
  reset_terminal_oscillation_ =
    terminal_alignment_ && (reset_terminal_oscillation_ || entering_terminal);

  const auto select_pivot = [&](const geometry_msgs::msg::Pose2D & target, double remaining) {
      pivot_sample_at_ = now;
      pivot_target_ = target;
      // Compare the robot position, not lattice starts that can snap to
      // opposite grid cells at the same physical pivot.
      pivot_target_->x = pose.pose.x;
      pivot_target_->y = pose.pose.y;
      pivot_error_ = remaining;
      pivot_direction_ = remaining > 0.0 ? 1 : -1;
      const bool same_position = previous &&
        std::hypot(pose.pose.x - previous->x, pose.pose.y - previous->y) <= kPivotPositionTolerance;
      // 同一位置的反向目标必须跨过一次重规划仍一致。等待时只仿真停车。
      if (same_position && previous_direction != 0 && pivot_direction_ != previous_direction) {
        const auto since = reverse_since.value_or(now);
        if (now - since < kPivotReverseHold) {
          pivot_reverse_since_ = since;
          pivot_direction_ = previous_direction;
        } else if (terminal_alignment_) {
          reset_terminal_oscillation_ = true;
        }
      }
    };

  if (terminal_heading) {
    // 已到目标位置容差内，直接对准真实目标航向，不再追随路径起始段的朝向。
    const double remaining = std::remainder(terminal_heading->yaw - pose.pose.theta, kFullTurn);
    if (std::abs(remaining) > terminal_heading->tolerance) {
      auto target = pose.pose;
      target.theta = terminal_heading->yaw;
      select_pivot(target, remaining);
    }
    return;
  }

  if (plan.poses.size() < 2 || plan.header.frame_id != pose.header.frame_id) {
    return;
  }

  const auto & start = plan.poses.front();
  if (std::hypot(start.x - pose.pose.x, start.y - pose.pose.y) > kPivotPositionTolerance) {
    return;
  }

  // Lattice 用同一位置的连续姿态表示原地转向。只处理车身附近的起始段。
  double turn = 0.0;
  for (std::size_t i = 1; i < plan.poses.size(); ++i) {
    const auto & point = plan.poses[i];
    if (std::hypot(point.x - start.x, point.y - start.y) > kSamePosition) {
      break;
    }
    turn += std::remainder(point.theta - plan.poses[i - 1].theta, kFullTurn);
  }
  if (std::abs(turn) < kPivotExitAngle) {
    return;
  }

  auto target = start;
  target.theta += turn;
  const bool same_position = previous &&
    std::hypot(pose.pose.x - previous->x, pose.pose.y - previous->y) <= kPivotPositionTolerance;
  const bool same_pivot = same_position &&
    std::abs(std::remainder(target.theta - previous->theta, kFullTurn)) <= kPivotExitAngle;
  const auto threshold = same_pivot ? kPivotExitAngle : kPivotEnterAngle;
  // 用规划的旋转方向解开跨 ±π 的转向。若已经转过目标，按较短角度收敛。
  const double direction = std::copysign(1.0, turn);
  double progress = direction * std::remainder(pose.pose.theta - start.theta, kFullTurn);
  if (progress < -kPivotEnterAngle) {
    progress += kFullTurn;
  }
  const double remaining = progress <= std::abs(turn) ?
    turn - direction * progress :
    std::remainder(target.theta - pose.pose.theta, kFullTurn);
  if (std::abs(remaining) > threshold) {
    select_pivot(target, remaining);
  }
}

dwb_msgs::msg::TrajectoryScore HotDwbLocalPlanner::coreScoringAlgorithm(
  const geometry_msgs::msg::Pose2D & pose, nav_2d_msgs::msg::Twist2D velocity,
  std::shared_ptr<dwb_msgs::msg::LocalPlanEvaluation> & results)
{
  using Sampling = TranslationFirstTrajectoryGenerator::Sampling;
  const auto generator =
    std::dynamic_pointer_cast<TranslationFirstTrajectoryGenerator>(traj_generator_);
  const bool moving = std::hypot(velocity.x, velocity.y) > trans_stopped_velocity_;
  if (!phases_.empty()) {
    // 分段控制器自己处理终点/途径点的减速和航向。内置 RotateToGoal 会在
    // 15 cm 内锁死所有平移，甚至会在短末段尚未开始时触发。碰撞 critic 始终保留。
    for (const auto & critic : critics_) {
      if (critic->getName() == "RotateToGoal") {
        critic->setScale(0.0);
      }
    }
  }
  if (!generator) {
    pivot_target_.reset();
    pivot_error_ = 0.0;
    pivot_direction_ = 0;
    pivot_reverse_since_.reset();
    pivot_sample_at_.reset();
    braking_for_pivot_ = false;
    terminal_alignment_ = false;
    reset_terminal_oscillation_ = false;
  } else if (phase_stop_ || pivot_reverse_since_ || (terminal_alignment_ && pivot_error_ == 0.0) ||
    (moving && (braking_for_pivot_ || pivot_error_ != 0.0)))
  {
    // 制动余滑可能超出转向点的识别范围，停稳前仍保持零速目标。
    braking_for_pivot_ = moving;
    generator->setSampling(Sampling::Stop);
  } else if (pivot_error_ == 0.0) {
    braking_for_pivot_ = false;
    generator->setSampling(drive_target_ ? Sampling::ManeuverDrive : Sampling::Normal);
  } else {
    braking_for_pivot_ = false;
    if (std::exchange(reset_terminal_oscillation_, false)) {
      // 终点首次对正或确认换向后，旧方向的振荡状态不应阻塞新的原地转向。
      for (const auto & critic : critics_) {
        if (critic->getName() == "Oscillation") {
          critic->reset();
        }
      }
    }
    generator->setSampling(pivot_error_ > 0.0 ? Sampling::LeftPivot : Sampling::RightPivot);
  }
  return DWBLocalPlanner::coreScoringAlgorithm(pose, velocity, results);
}

dwb_msgs::msg::TrajectoryScore HotDwbLocalPlanner::scoreTrajectory(
  const dwb_msgs::msg::Trajectory2D & trajectory, double best_score)
{
  if (drive_target_ && !trajectory.poses.empty()) {
    if (trajectory.velocity.x <= 0.0) {
      throw dwb_core::IllegalTrajectoryException("ManeuverLeg", "Forward leg requires translation");
    }
    // 对所有预测位姿执行原碰撞检查，并按直行终点距离、横向误差和航向优选。
    auto score = DWBLocalPlanner::scoreTrajectory(trajectory);
    const auto & end = trajectory.poses.back();
    const double dx = end.x - drive_target_->x;
    const double dy = end.y - drive_target_->y;
    const double lateral = -dx * std::sin(drive_target_->theta) + dy * std::cos(drive_target_->theta);
    const double yaw = std::remainder(end.theta - drive_target_->theta, kFullTurn);
    score.total = std::hypot(dx, dy) + std::abs(lateral) + 0.2 * std::abs(yaw) + obstacleBias(score);
    return score;
  }
  if (pivot_error_ == 0.0 || trajectory.poses.empty()) {
    return DWBLocalPlanner::scoreTrajectory(trajectory, best_score);
  }
  // 先完整检查原有轨迹约束和车体碰撞，再选转到目标角度附近的候选。
  auto score = DWBLocalPlanner::scoreTrajectory(trajectory);
  // 原地转向按前 1 秒的角度对正，碰撞仍按上面完整的预测轨迹检查。
  // 采样步等长，time_offsets 从零开始；末尾重复位姿的角度增量为零。
  const double step = trajectory.time_offsets.size() > 1 ?
    rclcpp::Duration(trajectory.time_offsets[1]).seconds() : 0.0;
  double advance = 0.0;
  double remaining_time = kPivotScoringHorizon;
  for (std::size_t i = 1; i < trajectory.poses.size(); ++i) {
    const double delta = std::remainder(
      trajectory.poses[i].theta - trajectory.poses[i - 1].theta, kFullTurn);
    if (step > 0.0 && remaining_time < step) {
      advance += delta * (remaining_time / step);
      break;
    }
    advance += delta;
    remaining_time -= step;
  }
  score.total = std::abs(pivot_error_ - advance) + obstacleBias(score);
  return score;
}

}  // namespace aether_dwb_hot

PLUGINLIB_EXPORT_CLASS(aether_dwb_hot::HotDwbLocalPlanner, nav2_core::Controller)
