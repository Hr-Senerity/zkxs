#include "aether_dwb_hot/hot_dwb.hpp"
#include "aether_dwb_hot/hot_checkers.hpp"
#include "aether_dwb_hot/translation_first.hpp"

#include <cmath>
#include <iostream>
#include <limits>
#include <memory>
#include <vector>
#include <dwb_core/exceptions.hpp>
#include <dwb_core/illegal_trajectory_tracker.hpp>

#include <gtest/gtest.h>
#include <nav2_util/lifecycle_node.hpp>
#include <rclcpp/rclcpp.hpp>

namespace
{

class ConstantCritic : public dwb_core::TrajectoryCritic
{
public:
  explicit ConstantCritic(double score) : score_(score) {}

  double scoreTrajectory(const dwb_msgs::msg::Trajectory2D &) override {return score_;}

private:
  double score_;
};

class BlockRotationCritic : public dwb_core::TrajectoryCritic
{
public:
  double scoreTrajectory(const dwb_msgs::msg::Trajectory2D & trajectory) override
  {
    if (trajectory.velocity.theta != 0.0) {
      throw dwb_core::IllegalTrajectoryException("TestObstacle", "blocked rotation");
    }
    return 0.0;
  }
};

class LateObstacleCritic : public dwb_core::TrajectoryCritic
{
public:
  double scoreTrajectory(const dwb_msgs::msg::Trajectory2D & trajectory) override
  {
    for (std::size_t i = 1; i < trajectory.time_offsets.size(); ++i) {
      const auto time = rclcpp::Duration(trajectory.time_offsets[i]).seconds();
      if (time > 1.0 && trajectory.poses[i].theta > 0.60) {
        throw dwb_core::IllegalTrajectoryException("TestObstacle", "collision after 1s");
      }
    }
    return 0.0;
  }
};

class PlannerFixture : public aether_dwb_hot::HotDwbLocalPlanner
{
public:
  using HotDwbLocalPlanner::ObstacleResume;
  using HotDwbLocalPlanner::PivotClock;
  using HotDwbLocalPlanner::RecoveryObservation;
  using HotDwbLocalPlanner::TerminalHeading;
  using HotDwbLocalPlanner::acceptManeuver;
  using HotDwbLocalPlanner::maneuverPhases;
  using HotDwbLocalPlanner::PhaseKind;
  using HotDwbLocalPlanner::selectPhase;

  void start(const nav2_util::LifecycleNode::SharedPtr & node,
    const std::string & first = "A", const std::string & second = "B")
  {
    auto a = std::make_shared<ConstantCritic>(2.0);
    auto b = std::make_shared<ConstantCritic>(3.0);
    a->initialize(node, first, "FollowPath", nullptr);
    b->initialize(node, second, "FollowPath", nullptr);
    critics_ = {a, b};
    short_circuit_trajectory_evaluation_ = false;
    trackCriticScales(node, "FollowPath");
  }

  void nextCycle() {applyCriticScales();}

  void startRollout(const nav2_util::LifecycleNode::SharedPtr & node)
  {
    node->declare_parameter("FollowPath.max_vel_x", 0.5);
    node->declare_parameter("FollowPath.max_speed_xy", 0.5);
    node->declare_parameter("FollowPath.max_vel_theta", 1.0);
    node->declare_parameter("FollowPath.acc_lim_x", 0.5);
    node->declare_parameter("FollowPath.decel_lim_x", -0.5);
    node->declare_parameter("FollowPath.acc_lim_theta", 0.8);
    node->declare_parameter("FollowPath.decel_lim_theta", -0.8);
    node->declare_parameter("FollowPath.sim_time", 1.7);
    node->declare_parameter("FollowPath.vtheta_samples", 30);
    auto generator = std::make_shared<aether_dwb_hot::TranslationFirstTrajectoryGenerator>();
    generator->initialize(node, "FollowPath");
    traj_generator_ = generator;
    short_circuit_trajectory_evaluation_ = true;
    debug_trajectory_details_ = false;
  }

  void blockRotation()
  {
    auto critic = std::make_shared<BlockRotationCritic>();
    critic->setScale(1.0);
    critics_.push_back(critic);
  }

  void blockLateRotation()
  {
    auto critic = std::make_shared<LateObstacleCritic>();
    critic->setScale(1.0);
    critics_.push_back(critic);
  }

  dwb_msgs::msg::Trajectory2D rollout(
    const nav_2d_msgs::msg::Path2D & plan, const geometry_msgs::msg::Pose2D & pose,
    const nav_2d_msgs::msg::Twist2D & velocity = nav_2d_msgs::msg::Twist2D{},
    PivotClock::time_point now = PivotClock::now(),
    std::optional<TerminalHeading> heading = std::nullopt)
  {
    nav_2d_msgs::msg::Pose2DStamped stamped_pose;
    stamped_pose.header = plan.header;
    stamped_pose.pose = pose;
    updatePivot(stamped_pose, plan, now, heading);
    std::shared_ptr<dwb_msgs::msg::LocalPlanEvaluation> results;
    return coreScoringAlgorithm(pose, velocity, results).traj;
  }
};

TEST(HotDwb, ObstacleResumeRequiresFreshIncreasingScansAtStandstill)
{
  using namespace std::chrono_literals;
  PlannerFixture::ObstacleResume gate;
  const auto origin = PlannerFixture::PivotClock::time_point{};
  const auto time = [&](auto offset) {return origin + offset;};
  const auto stamp = [&](auto offset) {
      return 1000000000LL + std::chrono::duration_cast<std::chrono::nanoseconds>(offset).count();
    };
  const auto observation = [&](auto offset) {
      return PlannerFixture::RecoveryObservation{stamp(offset), time(offset)};
    };
  nav_2d_msgs::msg::Twist2D forward, stopped, moving;
  forward.x = 0.1;
  moving.x = 0.1;
  EXPECT_TRUE(gate.ready(forward, moving, std::nullopt, time(0ms), stamp(0ms)));

  gate.block(time(10ms));
  EXPECT_FALSE(gate.ready(forward, stopped, observation(0ms), time(30ms), stamp(30ms)));
  EXPECT_FALSE(gate.ready(forward, stopped, observation(100ms), time(100ms), stamp(100ms)));
  EXPECT_FALSE(gate.ready(forward, stopped, observation(100ms), time(450ms), stamp(450ms)));
  // Braking interrupts an otherwise consistent observation window.
  EXPECT_FALSE(gate.ready(forward, moving, observation(500ms), time(500ms), stamp(500ms)));
  EXPECT_FALSE(gate.ready(forward, stopped, observation(600ms), time(600ms), stamp(600ms)));
  EXPECT_FALSE(gate.ready(forward, stopped, observation(900ms), time(900ms), stamp(900ms)));
  EXPECT_TRUE(gate.ready(forward, stopped, observation(1200ms), time(1200ms), stamp(1200ms)));
  EXPECT_TRUE(gate.ready(forward, moving, std::nullopt, time(1300ms), stamp(1300ms)));
}

TEST(HotDwb, ObstacleResumeRejectsClockSkewAndRestartsOnCandidateDirectionChange)
{
  using namespace std::chrono_literals;
  PlannerFixture::ObstacleResume gate;
  const auto origin = PlannerFixture::PivotClock::time_point{};
  nav_2d_msgs::msg::Twist2D left, right, stopped;
  left.theta = 0.25;
  right.theta = -0.25;
  gate.block(origin);
  const auto ready = [&](const auto & command, auto when, auto scan_time) {
      const auto stamp = [](auto offset) {
          return 1000000000LL +
                 std::chrono::duration_cast<std::chrono::nanoseconds>(offset).count();
        };
      const PlannerFixture::RecoveryObservation observation{stamp(scan_time), origin + when};
      return gate.ready(command, stopped, observation, origin + when, stamp(when));
    };
  EXPECT_FALSE(ready(left, 20ms, 100ms));   // Future acquisition timestamp.
  EXPECT_FALSE(ready(left, 600ms, 20ms));  // Old source frame received now.
  EXPECT_FALSE(ready(left, 700ms, 700ms));
  EXPECT_FALSE(ready(left, 1000ms, 1000ms));
  EXPECT_FALSE(ready(right, 1300ms, 1300ms));
  EXPECT_FALSE(ready(right, 1590ms, 1590ms));
  EXPECT_FALSE(ready(right, 1890ms, 1890ms));
  EXPECT_TRUE(ready(right, 1900ms, 1900ms));
}

TEST(HotDwb, ObstacleResumeTimesOutStaleSensorDuringSustainedBlocking)
{
  using namespace std::chrono_literals;
  PlannerFixture::ObstacleResume gate;
  const auto origin = PlannerFixture::PivotClock::time_point{};
  constexpr std::int64_t start_stamp = 1000000000LL;
  const PlannerFixture::RecoveryObservation initial{start_stamp, origin};
  EXPECT_FALSE(gate.scanTimedOut(std::nullopt, origin, start_stamp));
  gate.block(origin);
  EXPECT_FALSE(gate.scanTimedOut(std::nullopt, origin + 449ms, start_stamp + 449000000));
  gate.block(origin + 300ms);
  EXPECT_TRUE(gate.scanTimedOut(std::nullopt, origin + 450ms, start_stamp + 450000000));
  EXPECT_TRUE(gate.scanTimedOut(initial, origin + 450ms, start_stamp + 450000000));
  const PlannerFixture::RecoveryObservation fresh{start_stamp + 400000000, origin + 400ms};
  EXPECT_FALSE(gate.scanTimedOut(fresh, origin + 450ms, start_stamp + 450000000));
}

nav_2d_msgs::msg::Path2D pivotPlan(const std::vector<double> & headings)
{
  nav_2d_msgs::msg::Path2D plan;
  plan.header.frame_id = "odom";
  for (const auto heading : headings) {
    geometry_msgs::msg::Pose2D pose;
    pose.theta = heading;
    plan.poses.push_back(pose);
  }
  auto end = plan.poses.back();
  end.x = std::cos(end.theta);
  end.y = std::sin(end.theta);
  plan.poses.push_back(end);
  return plan;
}

nav_2d_msgs::msg::Path2D twoLegManeuver(int first = 30, int second = 12)
{
  nav_2d_msgs::msg::Path2D plan;
  plan.header.frame_id = "map";
  geometry_msgs::msg::Pose2D p;
  p.theta = -0.3;
  plan.poses.push_back(p);
  const auto pivot = [&](double angle) {
      const double start = p.theta;
      const int steps = static_cast<int>(std::ceil(std::abs(angle - start) / 0.025));
      for (int i = 1; i <= steps; ++i) {
        p.theta = start + (angle - start) * i / steps;
        plan.poses.push_back(p);
      }
    };
  const auto forward = [&](int count) {
      for (int i = 0; i < count; ++i) {
        p.x += 0.01 * std::cos(p.theta);
        p.y += 0.01 * std::sin(p.theta);
        plan.poses.push_back(p);
      }
    };
  pivot(0.0);
  forward(first);
  pivot(-1.0);
  forward(second);  // 途径点在原终点容差 15 cm 内。
  pivot(0.0);
  return plan;
}

TEST(HotDwb, RecognizesExtendedEscapeButRejectsOversizedRoutes)
{
  EXPECT_FALSE(PlannerFixture::maneuverPhases(twoLegManeuver(80, 40)).empty());
  EXPECT_FALSE(PlannerFixture::maneuverPhases(twoLegManeuver(95, 120)).empty());
  EXPECT_TRUE(PlannerFixture::maneuverPhases(twoLegManeuver(195, 40)).empty());
  EXPECT_TRUE(PlannerFixture::maneuverPhases(twoLegManeuver(130, 125)).empty());
}

TEST(HotDwb, ShortManeuverRetainsOrderedStopsAndProgressOnPathResend)
{
  const auto plan = twoLegManeuver();
  const auto phases = PlannerFixture::maneuverPhases(plan);
  ASSERT_EQ(phases.size(), 5u);
  PlannerFixture planner;
  planner.acceptManeuver(plan);
  const nav_2d_msgs::msg::Twist2D stopped;
  const auto at = [&](std::size_t i) {return plan.poses.at(phases[i].end);};
  ASSERT_NE(planner.selectPhase(plan.poses.front(), stopped), nullptr);
  EXPECT_EQ(planner.selectPhase(plan.poses.front(), stopped)->kind, PlannerFixture::PhaseKind::Pivot);
  auto almost_aligned = at(0);
  almost_aligned.theta += 0.0549;  // 实测此误差足以在首直线撞上相邻障碍格。
  EXPECT_EQ(planner.selectPhase(almost_aligned, stopped)->kind, PlannerFixture::PhaseKind::Pivot);
  EXPECT_EQ(planner.selectPhase(at(0), stopped)->kind, PlannerFixture::PhaseKind::Drive);
  auto rolling = stopped;
  rolling.x = 0.08;
  EXPECT_EQ(planner.selectPhase(at(1), rolling)->kind, PlannerFixture::PhaseKind::Drive);
  EXPECT_EQ(planner.selectPhase(at(1), stopped)->kind, PlannerFixture::PhaseKind::Pivot);
  planner.acceptManeuver(plan);
  EXPECT_EQ(planner.selectPhase(at(1), stopped)->end, phases[2].end);
  EXPECT_EQ(planner.selectPhase(at(2), stopped)->kind, PlannerFixture::PhaseKind::Drive);
  EXPECT_EQ(planner.selectPhase(at(3), stopped)->kind, PlannerFixture::PhaseKind::Pivot);
  auto turning = stopped;
  turning.theta = 0.3;
  EXPECT_EQ(planner.selectPhase(at(4), turning)->end, phases[4].end);
  EXPECT_EQ(planner.selectPhase(at(4), stopped), nullptr);
}

TEST(HotDwb, OrdinaryLatticeAndCurvedPathsKeepOriginalBehavior)
{
  EXPECT_TRUE(PlannerFixture::maneuverPhases(pivotPlan({0.0, 0.5, 1.0})).empty());
  auto curved = twoLegManeuver();
  const auto phases = PlannerFixture::maneuverPhases(curved);
  ASSERT_EQ(phases.size(), 5u);
  curved.poses[phases[1].begin + 2].theta += 0.03;
  EXPECT_TRUE(PlannerFixture::maneuverPhases(curved).empty());
}

TEST(HotDwb, StraightReplanToSameGoalResumesOrdinaryTracking)
{
  const auto original = twoLegManeuver();
  const auto phases = PlannerFixture::maneuverPhases(original);
  ASSERT_EQ(phases.size(), 5u);
  nav_2d_msgs::msg::Path2D coarse;
  coarse.header = original.header;
  // 后续局部直达重规划的直线每 2 cm 采样，旋转角间隔比原几何粗。
  for (auto i = phases[3].begin; i <= phases[3].end; i += 2) {
    coarse.poses.push_back(original.poses[i]);
  }
  for (auto i = phases[4].begin + 8; i <= phases[4].end; i += 8) {
    coarse.poses.push_back(original.poses[i]);
  }
  const auto arrive = original.poses.back();
  if (coarse.poses.back() != arrive) {
    coarse.poses.push_back(arrive);
  }
  const nav_2d_msgs::msg::Twist2D stopped;
  nav_2d_msgs::msg::Path2D dense;
  dense.header = original.header;
  dense.poses.assign(original.poses.begin() + phases[3].begin, original.poses.end());
  ASSERT_TRUE(PlannerFixture::maneuverPhases(dense).empty());

  PlannerFixture planner;
  planner.acceptManeuver(original);
  ASSERT_NE(planner.selectPhase(original.poses.front(), stopped), nullptr);
  planner.acceptManeuver(coarse);
  EXPECT_EQ(planner.selectPhase(coarse.poses.front(), stopped), nullptr);
  planner.acceptManeuver(dense);
  EXPECT_EQ(planner.selectPhase(dense.poses.front(), stopped), nullptr);

  planner.acceptManeuver(original);
  ASSERT_NE(planner.selectPhase(original.poses.front(), stopped), nullptr);
  nav_2d_msgs::msg::Path2D singleton;
  singleton.header = coarse.header;
  singleton.poses.push_back(arrive);
  planner.acceptManeuver(singleton);
  EXPECT_EQ(planner.selectPhase(original.poses.back(), stopped), nullptr);
}

TEST(HotDwb, AtomicChangesAffectActualDwbScoreAtNextCycle)
{
  rclcpp::init(0, nullptr);
  {
    auto node = std::make_shared<nav2_util::LifecycleNode>("dwb_score_test");
    PlannerFixture planner;
    planner.start(node);
    planner.nextCycle();
    const dwb_msgs::msg::Trajectory2D trajectory;
    EXPECT_DOUBLE_EQ(planner.scoreTrajectory(trajectory).total, 5.0);
    auto result = node->set_parameters_atomically({
      rclcpp::Parameter("FollowPath.A.scale", 2.0),
      rclcpp::Parameter("FollowPath.B.scale", 4.0)});
    ASSERT_TRUE(result.successful) << result.reason;
    EXPECT_DOUBLE_EQ(planner.scoreTrajectory(trajectory).total, 5.0);
    planner.nextCycle();
    EXPECT_DOUBLE_EQ(planner.scoreTrajectory(trajectory).total, 16.0);
    result = node->set_parameters_atomically({
      rclcpp::Parameter("FollowPath.A.scale", 9.0),
      rclcpp::Parameter("FollowPath.B.scale", std::numeric_limits<double>::infinity())});
    EXPECT_FALSE(result.successful);
    planner.nextCycle();
    EXPECT_DOUBLE_EQ(planner.scoreTrajectory(trajectory).total, 16.0);
  }
  rclcpp::shutdown();
}

TEST(HotDwb, TranslationOrderRetainsEverySampleAndTheOriginalPivotOrder)
{
  rclcpp::init(0, nullptr);
  {
    auto node = std::make_shared<nav2_util::LifecycleNode>("dwb_sample_order_test");
    for (const std::string name : {"Standard", "Ordered"}) {
      node->declare_parameter(name + ".max_vel_x", 0.5);
      node->declare_parameter(name + ".max_vel_theta", 1.0);
      node->declare_parameter(name + ".max_speed_xy", 0.5);
      node->declare_parameter(name + ".acc_lim_x", 0.5);
      node->declare_parameter(name + ".decel_lim_x", -0.5);
      node->declare_parameter(name + ".acc_lim_theta", 0.8);
      node->declare_parameter(name + ".decel_lim_theta", -0.8);
    }
    dwb_plugins::StandardTrajectoryGenerator standard;
    aether_dwb_hot::TranslationFirstTrajectoryGenerator ordered;
    standard.initialize(node, "Standard");
    ordered.initialize(node, "Ordered");
    nav_2d_msgs::msg::Twist2D velocity;
    for (const auto initial_velocity : {0.0, 0.15}) {
      velocity.x = initial_velocity;
      standard.startNewIteration(velocity);
      ordered.startNewIteration(velocity);
      std::vector<nav_2d_msgs::msg::Twist2D> translations;
      std::vector<nav_2d_msgs::msg::Twist2D> pivots;
      while (standard.hasMoreTwists()) {
        const auto sample = standard.nextTwist();
        auto & group = sample.x != 0.0 || sample.y != 0.0 ? translations : pivots;
        group.push_back(sample);
      }
      EXPECT_FALSE(translations.empty());
      EXPECT_FALSE(pivots.empty());
      translations.insert(translations.end(), pivots.begin(), pivots.end());
      std::vector<nav_2d_msgs::msg::Twist2D> actual;
      while (ordered.hasMoreTwists()) {
        actual.push_back(ordered.nextTwist());
      }
      EXPECT_EQ(actual, translations);
    }
  }
  rclcpp::shutdown();
}

TEST(HotDwb, HighYawSamplesRequireZeroTranslation)
{
  rclcpp::init(0, nullptr);
  {
    auto node = std::make_shared<nav2_util::LifecycleNode>("dwb_pivot_limits_test");
    node->declare_parameter("FollowPath.max_vel_x", 0.50);
    node->declare_parameter("FollowPath.max_speed_xy", 0.50);
    node->declare_parameter("FollowPath.max_vel_theta", 2.0);
    node->declare_parameter("FollowPath.max_vel_theta_moving", 1.0);
    node->declare_parameter("FollowPath.acc_lim_x", 0.50);
    node->declare_parameter("FollowPath.decel_lim_x", -0.50);
    node->declare_parameter("FollowPath.acc_lim_theta", 1.60);
    node->declare_parameter("FollowPath.decel_lim_theta", -1.60);
    node->declare_parameter("FollowPath.sim_time", 1.7);
    node->declare_parameter("FollowPath.vtheta_samples", 59);
    aether_dwb_hot::TranslationFirstTrajectoryGenerator generator;
    generator.initialize(node, "FollowPath");
    generator.startNewIteration(nav_2d_msgs::msg::Twist2D{});
    bool moving = false;
    bool full_left = false;
    bool full_right = false;
    while (generator.hasMoreTwists()) {
      const auto sample = generator.nextTwist();
      if (sample.x != 0.0 || sample.y != 0.0) {
        moving = true;
        EXPECT_LE(std::abs(sample.theta), 1.0);
      } else {
        EXPECT_LE(std::abs(sample.theta), 2.0);
        full_left = full_left || std::abs(sample.theta - 2.0) < 1e-9;
        full_right = full_right || std::abs(sample.theta + 2.0) < 1e-9;
      }
    }
    EXPECT_TRUE(moving);
    EXPECT_TRUE(full_left);
    EXPECT_TRUE(full_right);
    generator.setSampling(aether_dwb_hot::TranslationFirstTrajectoryGenerator::Sampling::ManeuverDrive);
    generator.startNewIteration(nav_2d_msgs::msg::Twist2D{});
    ASSERT_TRUE(generator.hasMoreTwists());
    while (generator.hasMoreTwists()) {
      const auto sample = generator.nextTwist();
      EXPECT_GT(sample.x, 0.0);
      EXPECT_LE(sample.x, 0.08);
      EXPECT_DOUBLE_EQ(sample.y, 0.0);
      EXPECT_LE(std::abs(sample.theta), 1.0);
    }
    using Sampling = aether_dwb_hot::TranslationFirstTrajectoryGenerator::Sampling;
    for (auto rotation : {Sampling::LeftPivot, Sampling::RightPivot}) {
      generator.setSampling(rotation);
      generator.startNewIteration(nav_2d_msgs::msg::Twist2D{});
      ASSERT_TRUE(generator.hasMoreTwists());
      while (generator.hasMoreTwists()) {
        const double yaw_rate = generator.nextTwist().theta;
        EXPECT_GT(rotation == Sampling::LeftPivot ? yaw_rate : -yaw_rate, 1e-6);
      }
    }
  }
  rclcpp::shutdown();
}

TEST(HotDwb, LatticePivotBrakesThenRotatesBeforeTranslating)
{
  rclcpp::init(0, nullptr);
  {
    auto node = std::make_shared<nav2_util::LifecycleNode>("dwb_pivot_test");
    PlannerFixture planner;
    planner.startRollout(node);
    const auto plan = pivotPlan({0.0, 0.39, 0.79, 1.57});
    geometry_msgs::msg::Pose2D pose;
    nav_2d_msgs::msg::Twist2D moving;
    moving.x = 0.20;
    const auto brake = planner.rollout(plan, pose, moving);
    EXPECT_DOUBLE_EQ(brake.velocity.x, 0.0);
    EXPECT_DOUBLE_EQ(brake.velocity.theta, 0.0);
    EXPECT_GT(brake.poses.back().x, 0.0);
    auto drifted = pose;
    drifted.x = 0.10;
    EXPECT_DOUBLE_EQ(planner.rollout(plan, drifted, moving).velocity.x, 0.0);

    const auto turn = planner.rollout(plan, pose);
    EXPECT_DOUBLE_EQ(turn.velocity.x, 0.0);
    EXPECT_GT(turn.velocity.theta, 0.0);

    pose.theta = 1.35;
    const auto replanned = pivotPlan({1.248249, 1.57});
    EXPECT_DOUBLE_EQ(planner.rollout(replanned, pose).velocity.x, 0.0);
    pose.theta = 1.51;
    EXPECT_GT(planner.rollout(replanned, pose).velocity.x, 0.0);
    EXPECT_GT(planner.rollout(replanned, pose).velocity.x, 0.0);

    pose.x = 0.20;
    pose.theta = 0.0;
    EXPECT_GT(planner.rollout(plan, pose).velocity.x, 0.0);
    pose.x = 0.0;
    EXPECT_GT(planner.rollout(pivotPlan({0.0, 0.0}), pose).velocity.x, 0.0);
    EXPECT_GT(planner.rollout(pivotPlan({0.0, 0.321751}), pose).velocity.theta, 0.0);
  }
  rclcpp::shutdown();
}

TEST(HotDwb, LatticePivotUsesPlannedDirectionAndKeepsCriticVeto)
{
  rclcpp::init(0, nullptr);
  {
    auto node = std::make_shared<nav2_util::LifecycleNode>("dwb_pivot_veto_test");
    PlannerFixture planner;
    planner.startRollout(node);
    const auto plan = pivotPlan({-3.0, 2.90, 2.50});
    geometry_msgs::msg::Pose2D pose;
    pose.theta = -3.0;
    const auto turn = planner.rollout(plan, pose);
    EXPECT_DOUBLE_EQ(turn.velocity.x, 0.0);
    EXPECT_LT(turn.velocity.theta, 0.0);
    planner.blockRotation();
    EXPECT_THROW(planner.rollout(plan, pose), dwb_core::NoLegalTrajectoriesException);
  }
  rclcpp::shutdown();
}

TEST(HotDwb, LatticePivotUsesHigherSmallAngleCommandsThenExits)
{
  rclcpp::init(0, nullptr);
  {
    auto node = std::make_shared<nav2_util::LifecycleNode>("dwb_pivot_speed_test");
    PlannerFixture planner;
    planner.startRollout(node);
    geometry_msgs::msg::Pose2D pose;
    const auto plan = pivotPlan({0.0, 0.46});
    const auto first = planner.rollout(pivotPlan({0.0, 0.26}), pose);
    const auto second = planner.rollout(plan, pose);
    pose.theta = 0.29;
    const auto close = planner.rollout(plan, pose);
    pose.theta = 0.31;
    const auto exit = planner.rollout(plan, pose);
    std::cout << "pivot commands 0.26/0.46/0.17 rad: "
              << first.velocity.theta << ", " << second.velocity.theta << ", "
              << close.velocity.theta << "; exit v=" << exit.velocity.x << '\n';
    EXPECT_DOUBLE_EQ(first.velocity.x, 0.0);
    EXPECT_DOUBLE_EQ(second.velocity.x, 0.0);
    EXPECT_DOUBLE_EQ(close.velocity.x, 0.0);
    EXPECT_GT(first.velocity.theta, 0.23);
    EXPECT_GT(second.velocity.theta, 0.45);
    EXPECT_LE(second.velocity.theta, 1.0);
    EXPECT_GT(close.velocity.theta, 0.0);
    EXPECT_LT(close.velocity.theta, first.velocity.theta);
    EXPECT_GT(exit.velocity.x, 0.0);
  }
  rclcpp::shutdown();
}

TEST(HotDwb, LatticePivotRejectsCollisionLateInFullRollout)
{
  rclcpp::init(0, nullptr);
  {
    auto node = std::make_shared<nav2_util::LifecycleNode>("dwb_pivot_late_collision_test");
    PlannerFixture planner;
    planner.startRollout(node);
    const auto plan = pivotPlan({0.0, 0.46});
    const geometry_msgs::msg::Pose2D pose;
    const auto preferred = planner.rollout(plan, pose);
    ASSERT_GE(preferred.time_offsets.size(), 2U);
    const double t_end = rclcpp::Duration(preferred.time_offsets.back()).seconds();
    EXPECT_NEAR(t_end, 1.7, 1e-6);
    EXPECT_GT(preferred.poses.back().theta, 0.60);
    for (std::size_t i = 1; i < preferred.time_offsets.size(); ++i) {
      if (rclcpp::Duration(preferred.time_offsets[i]).seconds() <= 1.0) {
        EXPECT_LT(preferred.poses[i].theta, 0.60);
      }
    }
    planner.blockLateRotation();
    const auto safe = planner.rollout(plan, pose);
    std::cout << "late collision w preferred/safe: "
              << preferred.velocity.theta << ", " << safe.velocity.theta << '\n';
    EXPECT_GT(safe.velocity.theta, 0.0);
    EXPECT_LT(safe.velocity.theta, preferred.velocity.theta);
    EXPECT_LE(safe.poses.back().theta, 0.60);
  }
  rclcpp::shutdown();
}

TEST(HotDwb, LatticeReversalWaitsAcrossIrregularReplans)
{
  rclcpp::init(0, nullptr);
  {
    auto node = std::make_shared<nav2_util::LifecycleNode>("dwb_pivot_reverse_test");
    PlannerFixture planner;
    planner.startRollout(node);
    const auto left = pivotPlan({0.0, 0.463647609});
    const auto right = pivotPlan({0.0, -0.321750554});
    geometry_msgs::msg::Pose2D pose;
    const auto begin = PlannerFixture::PivotClock::time_point{};
    const auto command = [&](const auto & plan, const int elapsed_ms) {
      return planner.rollout(
        plan, pose, nav_2d_msgs::msg::Twist2D{}, begin + std::chrono::milliseconds(elapsed_ms)
      ).velocity;
    };
    for (int t = 0; t < 1000; t += 67) {
      EXPECT_GT(command(left, t).theta, 0.0);
    }
    for (int t = 1000; t < 2200; t += 67) {
      const auto hold = command(right, t);
      EXPECT_DOUBLE_EQ(hold.x, 0.0);
      EXPECT_DOUBLE_EQ(hold.theta, 0.0);
    }
    for (int t = 2200; t < 3450; t += 67) {
      EXPECT_GT(command(left, t).theta, 0.0);
    }
    for (int t = 3450; t < 4950; t += 67) {
      EXPECT_DOUBLE_EQ(command(right, t).theta, 0.0);
    }
    EXPECT_DOUBLE_EQ(command(right, 4949).theta, 0.0);
    EXPECT_LT(command(right, 4951).theta, 0.0);
    EXPECT_LT(command(right, 5000).theta, 0.0);
    EXPECT_GT(command(left, 5600).theta, 0.0);
  }
  rclcpp::shutdown();
}

TEST(HotDwb, ReversalSurvivesOneNeutralFrameAndLatticeStartJitter)
{
  rclcpp::init(0, nullptr);
  {
    auto node = std::make_shared<nav2_util::LifecycleNode>("dwb_pivot_jitter_test");
    PlannerFixture planner;
    planner.startRollout(node);
    auto left = pivotPlan({0., 0.5});
    auto right = pivotPlan({0., -0.5});
    for (auto & point : left.poses) {point.x += 0.05;}
    for (auto & point : right.poses) {point.x -= 0.05;}
    const auto cmd = [&](const auto & path, int ms) {
        return planner.rollout(path, geometry_msgs::msg::Pose2D{},
          nav_2d_msgs::msg::Twist2D{}, PlannerFixture::PivotClock::time_point{} +
          std::chrono::milliseconds(ms)).velocity.theta;
      };
    EXPECT_GT(cmd(left, 0), 0.);
    EXPECT_DOUBLE_EQ(cmd(right, 67), 0.);
    cmd(pivotPlan({0., 0.}), 134);
    EXPECT_DOUBLE_EQ(cmd(right, 201), 0.);
    EXPECT_GT(cmd(left, 268), 0.);
    for (int ms = 335; ms < 1835; ms += 67) {
      EXPECT_DOUBLE_EQ(cmd(right, ms), 0.);
    }
    EXPECT_LT(cmd(right, 1836), 0.);
    planner.reset();
    EXPECT_GT(cmd(left, 1900), 0.);
  }
  rclcpp::shutdown();
}

TEST(HotDwb, TerminalHeadingUsesActualGoalAndAllowsNoTranslation)
{
  rclcpp::init(0, nullptr);
  {
    auto node = std::make_shared<nav2_util::LifecycleNode>("dwb_terminal_goal");
    PlannerFixture planner;
    planner.startRollout(node);
    const auto plan = pivotPlan({-2.220234, -2.8, -3.1});
    geometry_msgs::msg::Pose2D pose;
    pose.theta = -2.220234;
    const auto begin = PlannerFixture::PivotClock::time_point{};
    const PlannerFixture::TerminalHeading heading{0.0, 0.20};
    const auto command = [&](int elapsed) {
      return planner.rollout(plan, pose, nav_2d_msgs::msg::Twist2D{}, begin + std::chrono::milliseconds(elapsed),
                           heading).velocity;
    };
    // 原地阶段外保留实际规划方向；进入终点前有反向残留时只刹停。
    EXPECT_LT(planner.rollout(plan, pose, nav_2d_msgs::msg::Twist2D{}, begin).velocity.theta, 0.0);
    for (int t = 10; t <= 1509; t+=100) {
      EXPECT_DOUBLE_EQ(command(t).theta, 0.0);
    }
    EXPECT_GT(command(1511).theta, 0.0);
    pose.theta = -0.25;
    auto near_yaw = command(1600);
    EXPECT_DOUBLE_EQ(near_yaw.x, 0.0);
    EXPECT_GT(near_yaw.theta, 0.0);
    pose.theta = -0.19;
    auto done = command(1700);
    EXPECT_DOUBLE_EQ(done.x, 0.0);
    EXPECT_DOUBLE_EQ(done.theta, 0.0);
  }
  rclcpp::shutdown();
}

TEST(HotDwb, TerminalHeadingPreservesFullCollisionVeto)
{
  rclcpp::init(0, nullptr);
  {
    auto node = std::make_shared<nav2_util::LifecycleNode>("dwb_terminal_collision");
    PlannerFixture planner;
    planner.startRollout(node);
    const auto plan = pivotPlan({0.0, -0.46});
    const geometry_msgs::msg::Pose2D pose;
    const auto now = PlannerFixture::PivotClock::time_point{};
    const PlannerFixture::TerminalHeading heading{0.46, 0.20};
    auto unblocked = planner.rollout(plan, pose, nav_2d_msgs::msg::Twist2D{}, now, heading);
    EXPECT_GT(unblocked.velocity.theta, 0.60);
    planner.blockLateRotation();
    auto blocked = planner.rollout(plan, pose, nav_2d_msgs::msg::Twist2D{}, now, heading);
    EXPECT_GT(blocked.velocity.theta, 0.0);
    EXPECT_LT(blocked.velocity.theta, unblocked.velocity.theta);
    planner.blockRotation();
    EXPECT_THROW(planner.rollout(plan, pose, nav_2d_msgs::msg::Twist2D{}, now, heading),
                 dwb_core::NoLegalTrajectoriesException);
  }
  rclcpp::shutdown();
}

TEST(HotDwb, GoalCheckerUsesOnlyCommittedTolerance)
{
  rclcpp::init(0, nullptr);
  {
    auto node = std::make_shared<nav2_util::LifecycleNode>("goal_tolerance_test");
    aether_dwb_hot::HotGoalChecker checker;
    checker.initialize(node, "goal", nullptr);
    geometry_msgs::msg::Pose pose, target;
    pose.orientation.w = target.orientation.w = 1.0;
    pose.position.x = 0.30;
    const geometry_msgs::msg::Twist stopped;
    EXPECT_FALSE(checker.isGoalReached(pose, target, stopped));
    const auto invalid = node->set_parameters_atomically({
      rclcpp::Parameter("goal.xy_goal_tolerance", 0.40),
      rclcpp::Parameter("goal.yaw_goal_tolerance", -1.0)});
    EXPECT_FALSE(invalid.successful);
    EXPECT_FALSE(checker.isGoalReached(pose, target, stopped));
    const auto valid = node->set_parameters_atomically({
      rclcpp::Parameter("goal.xy_goal_tolerance", 0.40),
      rclcpp::Parameter("goal.yaw_goal_tolerance", 0.30)});
    EXPECT_TRUE(valid.successful);
    EXPECT_TRUE(checker.isGoalReached(pose, target, stopped));
  }
  rclcpp::shutdown();
}

TEST(HotDwb, RejectsDisablingEitherCollisionCritic)
{
  rclcpp::init(0, nullptr);
  {
    auto node = std::make_shared<nav2_util::LifecycleNode>("collision_scale_test");
    PlannerFixture planner;
    planner.start(node, "BaseObstacle", "ObstacleFootprint");
    for (const auto * critic : {"BaseObstacle", "ObstacleFootprint"}) {
      const auto key = std::string("FollowPath.") + critic + ".scale";
      const auto invalid = node->set_parameters_atomically({rclcpp::Parameter(key, 0.0)});
      EXPECT_FALSE(invalid.successful);
      EXPECT_DOUBLE_EQ(node->get_parameter(key).as_double(), 1.0);
      const auto valid = node->set_parameters_atomically({rclcpp::Parameter(key, 0.02)});
      EXPECT_TRUE(valid.successful);
    }
  }
  rclcpp::shutdown();
}

}  // namespace
