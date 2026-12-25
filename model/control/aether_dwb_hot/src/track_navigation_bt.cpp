#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <numbers>
#include <string>
#include <vector>

#include <behaviortree_cpp/bt_factory.h>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <nav2_util/robot_utils.hpp>
#include <nav_msgs/msg/path.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <tf2/utils.h>

namespace aether_dwb_hot
{
using Pose = geometry_msgs::msg::PoseStamped;
using Goals = std::vector<Pose>;
using Status = BT::NodeStatus;

// Keep the outgoing path out of DWB's local window at turns >= 120 degrees.
// Freeze the split for this leg, including any replans and guarded recoveries.
class TrackLegs : public BT::DecoratorNode
{
public:
  TrackLegs(const std::string & name, const BT::NodeConfig & cfg)
  : BT::DecoratorNode(name, cfg)
  {
    auto node = cfg.blackboard->get<rclcpp::Node::SharedPtr>("node");
    tf_ = cfg.blackboard->get<std::shared_ptr<tf2_ros::Buffer>>("tf_buffer");
    node->get_parameter("robot_base_frame", base_);
    node->get_parameter("transform_tolerance", tolerance_);
  }

  static BT::PortsList providedPorts()
  {
    return {BT::BidirectionalPort<Goals>("goals"), BT::BidirectionalPort<Goals>("leg")};
  }

  void halt() override
  {
    pending_.clear();
    BT::DecoratorNode::halt();
  }

private:
  static std::size_t legSize(const Pose & start, const Goals & goals)
  {
    for (std::size_t i = 0; i + 1 < goals.size(); ++i) {
      const auto & a = (i ? goals[i - 1] : start).pose.position;
      const auto & b = goals[i].pose.position;
      const auto & c = goals[i + 1].pose.position;
      const double x = b.x - a.x, y = b.y - a.y;
      const double u = c.x - b.x, v = c.y - b.y;
      const double scale = std::hypot(x, y) * std::hypot(u, v);
      if (scale > 1e-8 && x * u + y * v <= -0.5 * scale) {
        return i + 1;
      }
    }
    return goals.size();
  }

  Status tick() override
  {
    Goals goals;
    if (!getInput("goals", goals) || goals.empty()) {
      resetChild();
      pending_.clear();
      return Status::FAILURE;
    }
    if (status() != Status::RUNNING || goals != pending_) {
      resetChild();  // Also cancel an in-flight action on external preemption.
      Pose start;
      if (!nav2_util::getCurrentPose(start, *tf_, goals.front().header.frame_id, base_, tolerance_)) {
        pending_.clear();
        return Status::FAILURE;
      }
      const auto split = goals.begin() + legSize(start, goals);
      tail_.assign(split, goals.end());
      setOutput("leg", Goals(goals.begin(), split));
      pending_ = goals;
    }
    setStatus(Status::RUNNING);
    const auto result = child_node_->executeTick();
    if (result == Status::RUNNING) {
      // Reflect RemovePassedGoals in Nav2 feedback without losing later legs.
      Goals active;
      if (!getInput("leg", active) || active.empty()) {
        resetChild();
        return Status::FAILURE;
      }
      active.insert(active.end(), tail_.begin(), tail_.end());
      if (active != pending_) {
        pending_ = active;
        setOutput("goals", active);
      }
      return result;
    }
    resetChild();
    pending_.clear();
    if (result != Status::SUCCESS || tail_.empty()) {
      return result;
    }
    // Only a completed FollowPath may consume the turnaround waypoint.
    setOutput("goals", tail_);
    return Status::RUNNING;
  }

  Goals pending_, tail_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  std::string base_{"base_link"};
  double tolerance_{0.1};
};

// Only reuse a plan while making progress on it. The BT also checks
// IsPathValid every cycle and caps the lifetime even on an open straight.
class TrackProgress : public BT::ConditionNode
{
public:
  TrackProgress(const std::string & name, const BT::NodeConfig & cfg)
  : BT::ConditionNode(name, cfg) {}

  static BT::PortsList providedPorts()
  {
    return {BT::InputPort<Pose>("pose"), BT::InputPort<nav_msgs::msg::Path>("path")};
  }

private:
  using Clock = std::chrono::steady_clock;

  Status tick() override
  {
    Pose robot;
    nav_msgs::msg::Path path;
    if (!getInput("pose", robot) || !getInput("path", path) || path.poses.empty() ||
      path.header.frame_id != robot.header.frame_id)
    {
      return Status::FAILURE;
    }
    const auto & p = robot.pose.position;
    const auto distance = [&](const Pose & q) {
        return std::hypot(q.pose.position.x - p.x, q.pose.position.y - p.y);
      };
    if (std::none_of(path.poses.begin(), path.poses.end(),
        [&](const Pose & q) {return distance(q) <= 0.25;}))
    {
      return Status::FAILURE;
    }
    const auto now = Clock::now();
    if (!seen_ || path.header.stamp != stamp_ || distance(anchor_) >= 0.02 ||
      std::abs(std::remainder(tf2::getYaw(robot.pose.orientation) -
      tf2::getYaw(anchor_.pose.orientation), 2.0 * std::numbers::pi)) >= 0.07)
    {
      anchor_ = robot;
      stamp_ = path.header.stamp;
      moved_ = now;
      seen_ = true;
    }
    return now - moved_ < std::chrono::milliseconds(650) ? Status::SUCCESS : Status::FAILURE;
  }

  Pose anchor_;
  builtin_interfaces::msg::Time stamp_;
  Clock::time_point moved_;
  bool seen_{false};
};
// Children, in order: plan a candidate, validate it, check progress and
// validity on the active path, and follow. Never point ComputePath at the
// active path: its abort and halt handlers explicitly publish an empty path.
class TrackRoute : public BT::ControlNode
{
  using Path = nav_msgs::msg::Path;
  using Odom = nav_msgs::msg::Odometry;
  using Clock = std::chrono::steady_clock;
  using Time = Clock::time_point;
  enum Child : size_t {Plan, Candidate, Active, Follow};

public:
  TrackRoute(const std::string & name, const BT::NodeConfig & cfg)
  : BT::ControlNode(name, cfg),
    node_(cfg.blackboard->get<rclcpp::Node::SharedPtr>("node")),
    through_(cfg.input_ports.count("goals") != 0)
  {
    group_ = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false);
    executor_.add_callback_group(group_, node_->get_node_base_interface());
    rclcpp::SubscriptionOptions options;
    options.callback_group = group_;
    hold_ = node_->create_publisher<geometry_msgs::msg::TwistStamped>(
      "/navigation/internal/behavior", rclcpp::QoS(1).best_effort());
    odom_ = node_->create_subscription<Odom>(
      "/odom", rclcpp::SensorDataQoS().keep_last(1),
      [this](Odom::ConstSharedPtr msg) {sample_ = std::move(msg);}, options);
  }

  static BT::PortsList providedPorts()
  {
    return {BT::InputPort<Pose>("goal"), BT::InputPort<Goals>("goals"),
      BT::InputPort<Path>("candidate"), BT::OutputPort<Path>("path"),
      BT::BidirectionalPort<uint16_t>("plan_error"), BT::BidirectionalPort<uint16_t>("motion_error"),
      BT::OutputPort<bool>("exhausted"), BT::OutputPort<bool>("retreat_due"),
      BT::InputPort<bool>("spent"), BT::BidirectionalPort<bool>("post_stop")};
  }

  void halt() override
  {
    BT::ControlNode::halt();
    clear();
  }

private:
  // FollowPath supplies its own scan freshness, collision and braking checks.
  // Odometry distinguishes a blocked start (retain checked ReverseExit) from
  // an interruption during travel. A single valid plan cannot renew the timer.
  void clear()
  {
    active_ = planning_ = travelled_ = post_stop_ = false;
    goal_wait_ = false;
    next_hold_ = {};
    check_ = accepted_ = deadline_ = last_motion_ = {};
    clear_since_ = last_clear_ = retry_since_ = moving_since_ = {};
    goals_.clear();
  }

  Status finish(Status result)
  {
    haltChildren();
    clear();
    return result;
  }

  Status step(Child child)
  {
    const auto result = children_nodes_[child]->executeTick();
    if (result != Status::RUNNING) {haltChild(child);}
    return result;
  }

  // Consecutive valid routes can still alternate between opposite turns.
  // Compare the first drive direction to the start of this confirmation
  // interval, ignoring header stamps and pure rotation samples.
  static double departure(const Path & path)
  {
    const auto & start = path.poses.front().pose.position;
    for (const auto & q : path.poses) {
      const auto & p = q.pose.position;
      if (std::hypot(p.x - start.x, p.y - start.y) >= .20) {
        return std::atan2(p.y - start.y, p.x - start.x);
      }
    }
    return tf2::getYaw(path.poses.back().pose.orientation);
  }

  uint16_t noRoute() const {return through_ ? 308 : 208;}

  bool obstacleError(uint16_t code) const
  {
    // Nav2 START_OCCUPIED, GOAL_OCCUPIED and NO_VALID_PATH only.
    if (through_) {return code == 305 || code == 306 || code == 308;}
    return code == 205 || code == 206 || code == 208;
  }

  Status expired()
  {
    setOutput("exhausted", true);
    const bool blocked_goal = goal_wait_;
    RCLCPP_WARN(node_->get_logger(), "TrackRoute: %s wait expired",
      blocked_goal ? "goal footprint" : "obstacle");
    finish(Status::FAILURE);
    setOutput("plan_error", blocked_goal ? uint16_t{206} : noRoute());
    return Status::FAILURE;
  }

  void waitForRoute(Time now)
  {
    using namespace std::chrono_literals;
    if (active_) {haltChild(Follow);}
    if (planning_) {haltChild(Plan);}
    // Nav2 reads these fields even on an external cancellation. A transient
    // failure under retry is not a terminal action error.
    setOutput("plan_error", uint16_t{0});
    setOutput("motion_error", uint16_t{0});
    planning_ = active_ = false;
    clear_since_ = moving_since_ = {};
    check_ = now + 200ms;
    if (deadline_ == Time{}) {
      // Include time already spent stopped inside the controller. Neither
      // repeated zeroes nor a successful plan restart the navigation outlet's 6 s clock.
      deadline_ = last_motion_ + 5500ms;
      RCLCPP_INFO(node_->get_logger(), "TrackRoute: blocked during travel; hold and replan");
    }
  }

  Status tick() override
  {
    using namespace std::chrono_literals;
    if (children_nodes_.size() != 4) {throw BT::RuntimeError("TrackRoute needs four children");}
    Goals goals;
    Pose goal;
    if (through_) {
      if (!getInput("goals", goals) || goals.empty()) {return finish(Status::FAILURE);}
    } else {
      if (!getInput("goal", goal)) {return finish(Status::FAILURE);}
      goals.push_back(goal);
    }
    if (status() != Status::RUNNING || goals != goals_) {
      haltChildren();
      clear();
      goals_ = goals;
      // ArcRetreat reports success only at standstill. A costmap locked by
      // the first search can miss a clearance arriving during that search.
      // Start an independent, bounded stationary replan from the measured
      // pose and reuse the same stability checks as an in-flight hold.
      if (!through_ && getInput("post_stop", post_stop_) && post_stop_) {
        setOutput("post_stop", false);
        travelled_ = true;
        deadline_ = Clock::now() + 4400ms;
        RCLCPP_INFO(node_->get_logger(), "TrackRoute: stopped after retreat, replan original goal");
      }
      setOutput("plan_error", uint16_t{0});
      setOutput("motion_error", uint16_t{0});
      setOutput("exhausted", false);
      setOutput("retreat_due", false);
    }
    setStatus(Status::RUNNING);
    executor_.spin_some();
    const auto now = Clock::now();
    const double age = sample_ ? (node_->now() - rclcpp::Time(
        sample_->header.stamp, node_->get_clock()->get_clock_type())).seconds() : 1.;
    const bool fresh = age >= -0.05 && age <= 0.20;
    const double v = fresh ? std::abs(sample_->twist.twist.linear.x) : 0.;
    const double w = fresh ? std::abs(sample_->twist.twist.angular.z) : 0.;
    const bool stopped = fresh && v < 0.01 && w < 0.025;
    const bool moving = active_ && fresh && (v > 0.02 || w > 0.08);
    if (moving) {
      travelled_ = true;
      last_motion_ = now;
      post_stop_ = false;
      if (moving_since_ == Time{}) {moving_since_ = now;}
      if (now - moving_since_ >= 160ms) {deadline_ = {};}
    } else {
      moving_since_ = {};
    }
    if (deadline_ != Time{} && now >= deadline_) {
      return expired();
    }

    // The 200 ms route checks leave gaps with no running planner Action.
    // Prove each stationary retry directly, without starting a competing Wait.
    if (!active_ && deadline_ != Time{} && fresh && now >= next_hold_) {
      geometry_msgs::msg::TwistStamped pulse;
      pulse.header.frame_id = "base_link";
      pulse.header.stamp = node_->now();
      hold_->publish(pulse);
      if (next_hold_ == Time{}) {next_hold_ = now;}
      next_hold_ += ((now - next_hold_) / 50ms + 1) * 50ms;
    }

    // Hand off a sustained blockage early enough for the reverse planner,
    // fresh scan, stopped-state handshake and brakes. Never extend the stop
    // watchdog or interrupt the last few confirmations of a clearing path.
    bool spent = true;
    if (!through_ && !goal_wait_ && !post_stop_ && !active_ && deadline_ != Time{} && stopped &&
        getInput("spent", spent) && !spent && deadline_ - now <= 2750ms &&
        (clear_since_ == Time{} || deadline_ - now <= 1950ms))
    {
      if (deadline_ - now < 1500ms) {return expired();}
      finish(Status::FAILURE);
      setOutput("retreat_due", true);
      setOutput("plan_error", noRoute());
      RCLCPP_INFO(node_->get_logger(), "TrackRoute: sustained blockage, check guarded retreat");
      return Status::FAILURE;
    }
    if (!active_ && deadline_ != Time{} && !stopped) {
      clear_since_ = {};
      if (planning_) {haltChild(Plan); planning_ = false;}
      return Status::RUNNING;
    }

    if (!planning_ && now >= check_) {
      check_ = now + 125ms;
      if (!active_ || now - accepted_ >= 2s || retry_since_ != Time{} ||
        step(Active) != Status::SUCCESS)
      {
        planning_ = true;
        started_ = now;
      }
    }
    if (planning_) {
      const auto plan = step(Plan);
      // RemovePassedGoals may have shortened this leg. TrackLegs handles
      // external replacement and will cancel this entire subtree in that case.
      if (through_) {getInput("goals", goals_);}
      planning_ = plan == Status::RUNNING;
      if (planning_) {
        if (active_ && travelled_ && now - started_ >= 125ms && now >= check_) {
          check_ = now + 125ms;
          if (step(Active) == Status::SUCCESS) {return Status::RUNNING;}
          waitForRoute(now);
        }
        return Status::RUNNING;
      }
      Path candidate;
      const bool found = plan == Status::SUCCESS &&
        getInput("candidate", candidate) && !candidate.poses.empty();
      const bool holding = !active_ && deadline_ != Time{};
      // At initial dispatch the lattice has just checked the start. Preserve
      // the special padded-start handling used immediately after a retreat.
      if (found && ((!active_ && !holding) || step(Candidate) == Status::SUCCESS)) {
        if (holding) {
          const double direction = departure(candidate);
          if (!std::isfinite(direction)) {return expired();}
          const bool sameDeparture = std::abs(std::remainder(
              direction - departure_, 2. * std::numbers::pi)) <= .35;
          if (clear_since_ == Time{} || now - last_clear_ > 400ms || !sameDeparture) {
            departure_ = direction;
            clear_since_ = now;
          }
          last_clear_ = now;
          if (now - clear_since_ < 600ms) {
            check_ = now + 200ms;
            return Status::RUNNING;
          }
          // Do not start a new action at the deadline and immediately brake it.
          if (Clock::now() + 450ms >= deadline_) {return expired();}
          RCLCPP_INFO(node_->get_logger(), "TrackRoute: stable route; resume tracking");
        }
        goal_wait_ = false;
        setOutput("path", candidate);
        active_ = true;
        accepted_ = now;
        retry_since_ = clear_since_ = {};
        check_ = now + 125ms;
      } else {
        uint16_t code = 0;
        if (found) {
          code = noRoute();
          setOutput("plan_error", code);
        } else if (!getInput("plan_error", code)) {
          return finish(Status::FAILURE);
        }
        // A goal footprint failure can also occur after departure. Halt the
        // current path immediately and never extend an existing stop window.
        // Only the task executor can reopen a new window after a verified stop.
        if (!through_ && code == 206) {
          if (!goal_wait_) {
            goal_wait_ = true;
            auto end = now + 4200ms;
            if (travelled_ && last_motion_ != Time{}) {
              end = std::min(end, last_motion_ + 5500ms);
            }
            if (deadline_ == Time{} || deadline_ > end) {deadline_ = end;}
            RCLCPP_INFO(node_->get_logger(), "TrackRoute: waiting for goal clearance");
          }
          waitForRoute(now);
          return Status::RUNNING;
        }
        if (goal_wait_) {
          // Never turn a different error into a retryable occupied goal.
          finish(Status::FAILURE);
          setOutput("exhausted", true);
          setOutput("plan_error", code);
          return Status::FAILURE;
        }
        if (!travelled_ || !obstacleError(code)) {
          return finish(Status::FAILURE);
        }
        if (retry_since_ == Time{}) {retry_since_ = now;}
        if (code == noRoute() && moving && now - retry_since_ < 500ms &&
          now - accepted_ < 2500ms && step(Active) == Status::SUCCESS)
        {
          setOutput("plan_error", uint16_t{0});
          check_ = now + 125ms;
          RCLCPP_INFO(node_->get_logger(), "TrackRoute: rechecked moving path; retry refresh");
        } else {
          waitForRoute(now);
          return Status::RUNNING;
        }
      }
    }
    if (!active_) {return Status::RUNNING;}
    const auto result = step(Follow);
    if (result == Status::RUNNING) {return result;}
    uint16_t error = 0;
    if (result == Status::FAILURE && travelled_ && getInput("motion_error", error) &&
      (error == 104 || error == 105 || error == 106))
    {
      waitForRoute(now);
      return Status::RUNNING;
    }
    return finish(result);
  }

  rclcpp::Node::SharedPtr node_;
  rclcpp::CallbackGroup::SharedPtr group_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  rclcpp::Subscription<Odom>::SharedPtr odom_;
  Odom::ConstSharedPtr sample_;
  const bool through_;
  bool active_{false}, planning_{false}, travelled_{false}, post_stop_{false};
  bool goal_wait_{false};
  Goals goals_;
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr hold_;
  Time next_hold_{};
  Time check_, accepted_, started_, deadline_, last_motion_;
  double departure_{0.};
  Time clear_since_, last_clear_, retry_since_, moving_since_;
};

// A second attempt needs a new situation. Compare against the pose AFTER
// the preceding attempt, so our own reverse motion cannot earn another one.
// The local grid is used only to permit re-planning, never to clear a path.
class RetreatChange : public BT::ConditionNode
{
  using Grid = nav_msgs::msg::OccupancyGrid;
public:
  RetreatChange(const std::string & name, const BT::NodeConfig & cfg)
  : BT::ConditionNode(name, cfg),
    node_(cfg.blackboard->get<rclcpp::Node::SharedPtr>("node"))
  {
    group_ = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false);
    executor_.add_callback_group(group_, node_->get_node_base_interface());
    rclcpp::SubscriptionOptions options;
    options.callback_group = group_;
    grid_ = node_->create_subscription<Grid>(
      "/local_costmap/costmap", rclcpp::SensorDataQoS().keep_last(1),
      [this](Grid::ConstSharedPtr msg) {latest_ = std::move(msg);}, options);
  }

  static BT::PortsList providedPorts()
  {
    return {BT::InputPort<bool>("checked"), BT::InputPort<Pose>("pose"),
      BT::InputPort<Pose>("previous")};
  }

  Status tick() override
  {
    bool checked;
    Pose pose, prior;
    if (!getInput("checked", checked) || !getInput("pose", pose)) {return Status::FAILURE;}
    executor_.spin_some();
    const auto & p = pose.pose.position;
    if (!checked) {
      previous_ = fresh(pose) ? latest_ : nullptr;
      return Status::SUCCESS;
    }
    if (!getInput("previous", prior) || pose.header.frame_id != prior.header.frame_id) {
      return Status::FAILURE;
    }
    const auto & q = prior.pose.position;
    const double turn = std::remainder(tf2::getYaw(pose.pose.orientation) -
      tf2::getYaw(prior.pose.orientation), 2. * std::numbers::pi);
    const double moved = std::hypot(p.x - q.x, p.y - q.y);
    const bool changed = moved >= .12 || std::abs(turn) >= .35;
    const bool obstacle = !changed && previous_ && fresh(pose) && sceneChanged(p.x, p.y);
    RCLCPP_INFO(node_->get_logger(),
      "RetreatChange: travel=%.3f turn=%.3f obstacle_change=%d retry=%d",
      moved, turn, int(obstacle), int(changed || obstacle));
    return changed || obstacle ? Status::SUCCESS : Status::FAILURE;
  }

private:
  bool fresh(const Pose & pose) const
  {
    if (!latest_ || latest_->header.frame_id != pose.header.frame_id) {return false;}
    const double age = (node_->now() - rclcpp::Time(
        latest_->header.stamp, node_->get_clock()->get_clock_type())).seconds();
    const auto & m = latest_->info;
    return age >= -.05 && age < .85 && std::abs(m.resolution - .05) < 1.e-6 &&
      std::abs(tf2::getYaw(m.origin.orientation)) < .001 &&
      latest_->data.size() == size_t(m.width) * m.height;
  }

  static int cell(const Grid & grid, double x, double y)
  {
    const auto & m = grid.info;
    const double i = (x - m.origin.position.x) / m.resolution;
    const double j = (y - m.origin.position.y) / m.resolution;
    if (!(i >= 0 && j >= 0 && i < m.width && j < m.height)) {return -1;}
    return grid.data[size_t(j) * m.width + size_t(i)];
  }

  bool sceneChanged(double x, double y) const
  {
    if (previous_->header.frame_id != latest_->header.frame_id ||
      rclcpp::Time(latest_->header.stamp) <= rclcpp::Time(previous_->header.stamp))
    {
      return false;
    }
    int different = 0;
    for (int i = -16; i <= 16; ++i) {
      for (int j = -16; j <= 16; ++j) {
        const double a = x + i * .05, b = y + j * .05;
        const int old = cell(*previous_, a, b), now = cell(*latest_, a, b);
        if (old >= 0 && now >= 0 && (old == 100) != (now == 100) && ++different >= 4) {
          return true;
        }
      }
    }
    return false;
  }

  rclcpp::Node::SharedPtr node_;
  rclcpp::CallbackGroup::SharedPtr group_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  rclcpp::Subscription<Grid>::SharedPtr grid_;
  Grid::ConstSharedPtr previous_, latest_;
};

class TrackFirstGoal : public BT::ConditionNode
{
public:
  TrackFirstGoal(const std::string & name, const BT::NodeConfig & cfg)
  : BT::ConditionNode(name, cfg) {}
  static BT::PortsList providedPorts()
  {
    return {BT::InputPort<Goals>("goals"), BT::OutputPort<Pose>("goal")};
  }
  Status tick() override
  {
    Goals goals;
    if (!getInput("goals", goals) || goals.empty()) {return Status::FAILURE;}
    setOutput("goal", goals.front());
    return Status::SUCCESS;
  }
};
}  // namespace aether_dwb_hot

BT_REGISTER_NODES(factory)
{
  factory.registerNodeType<aether_dwb_hot::RetreatChange>("RetreatChange");
  factory.registerNodeType<aether_dwb_hot::TrackRoute>("TrackRoute");
  factory.registerNodeType<aether_dwb_hot::TrackFirstGoal>("TrackFirstGoal");
  factory.registerNodeType<aether_dwb_hot::TrackLegs>("TrackLegs");
  factory.registerNodeType<aether_dwb_hot::TrackProgress>("TrackProgress");
}
