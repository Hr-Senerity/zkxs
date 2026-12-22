#include <gtest/gtest.h>

#include <limits>
#include <string_view>

#include "zkxs_velocity_arbiter/arbiter.hpp"

namespace zkxs_velocity_arbiter
{
namespace
{
constexpr int64_t ms = 1000000;

class ArbiterTest : public testing::Test
{
protected:
  Arbiter arbiter{{250 * ms, 250 * ms, 200 * ms, 25 * ms, 150 * ms}};
  Time time{5000 * ms, 5000 * ms};

  void advance(int64_t elapsed_ms)
  {
    time.steady += elapsed_ms * ms;
    time.ros += elapsed_ms * ms;
  }
  void health(bool stopped = true, bool estop = false, bool healthy = true)
  {
    arbiter.health(time, time.ros, healthy, estop, stopped);
  }
  void park(bool stopped = true, bool healthy = true)
  {
    arbiter.health(time, time.ros, healthy, false, stopped, 0, false, false, true);
  }
  void auth(uint64_t epoch, Source source, bool handoff = true)
  {
    arbiter.authorize(time, time.ros, epoch, source, handoff);
  }
  Output out() {return arbiter.tick(time);}
  void zero()
  {
    const auto output = out();
    EXPECT_DOUBLE_EQ(output.velocity.lateral, 0);
    EXPECT_DOUBLE_EQ(output.velocity.forward, 0);
    EXPECT_DOUBLE_EQ(output.velocity.yaw, 0);
  }
  void arm(Source source, uint64_t epoch)
  {
    health();
    auth(epoch, source);
    ASSERT_EQ(out().state, State::waiting_for_stop);
    advance(20);
    health();
    advance(100);
    health();
    auth(epoch, source);
    advance(50);
    health();
    ASSERT_EQ(out().state, State::waiting_for_command);
  }
  Command cmd(uint64_t epoch = 0, uint64_t seq = 1) const
  {
    return {time.ros, {2, 0, 0, 0, 0, 3}, epoch, seq, true};
  }

  void refresh(Source source, int64_t elapsed_ms)
  {
    advance(elapsed_ms);
    health();
    auth(1, source);
  }
};
}

TEST_F(ArbiterTest, AllSourcesPassPlanarVelocityOnlyWhileAuthorized)
{
  for (const auto source : {Source::navigation, Source::vision, Source::teleop}) {
    advance(10);
    const auto epoch = out().epoch + 1;
    auto input = cmd(epoch);
    input.twist = {.2, -.3, 0, 0, 0, .4};
    arbiter.command(time, source, input);
    zero();
    arm(source, epoch);
    advance(10);
    input.stamp = time.ros;
    arbiter.command(time, source, input);
    EXPECT_DOUBLE_EQ(out().velocity.forward, .2);
    EXPECT_DOUBLE_EQ(out().velocity.lateral, -.3);
    EXPECT_DOUBLE_EQ(out().velocity.yaw, .4);
    advance(10);
    auth(epoch + 1, Source::none);
    zero();
    advance(10);
    auth(epoch, source);
    input.stamp = time.ros;
    ++input.sequence;
    arbiter.command(time, source, input);
    zero();
    EXPECT_EQ(out().source, Source::none);
  }
}

TEST_F(ArbiterTest, BothNavigationReverseGuardsRejectLateralVelocity)
{
  for (const auto kind : {NavigationCommand::recovery, NavigationCommand::planned}) {
    advance(10);
    arm(Source::navigation, out().epoch + 1);
    advance(10);
    auto input = cmd();
    input.twist = {-.02, .01, 0, 0, 0, 0};
    arbiter.command(time, Source::navigation, input, kind);
    zero();
    EXPECT_EQ(out().source, Source::none);
    EXPECT_STREQ(out().reason, kind == NavigationCommand::recovery ?
      "INVALID_NAVIGATION_RETREAT" : "INVALID_PLANNED_NAVIGATION_REVERSE");
  }
}

TEST_F(ArbiterTest, PlannedForwardPermitsLateralButNonPlanarComponentsRevoke)
{
  for (int index : {2, 3, 4}) {
    advance(10);
    arm(Source::navigation, out().epoch + 1);
    advance(10);
    auto input = cmd();
    input.twist = {.2, -.1, 0, 0, 0, 0};
    arbiter.command(time, Source::navigation, input, NavigationCommand::planned);
    EXPECT_DOUBLE_EQ(out().velocity.lateral, -.1);
    advance(10);
    input.stamp = time.ros;
    input.twist[index] = .01;
    arbiter.command(time, Source::navigation, input, NavigationCommand::planned);
    zero();
    EXPECT_EQ(out().source, Source::none);
  }
}

TEST_F(ArbiterTest, LateralTimeoutAndNonFiniteInputLockZero)
{
  arm(Source::teleop, 1);
  advance(10);
  auto input = cmd(1);
  input.twist = {0, -.3, 0, 0, 0, 0};
  arbiter.command(time, Source::teleop, input);
  EXPECT_DOUBLE_EQ(out().velocity.lateral, -.3);
  refresh(Source::teleop, 120);
  advance(81);
  zero();
  EXPECT_EQ(out().source, Source::none);
  advance(10);
  arm(Source::teleop, 2);
  advance(10);
  input = cmd(2);
  input.twist[1] = std::numeric_limits<double>::quiet_NaN();
  arbiter.command(time, Source::teleop, input);
  zero();
  EXPECT_EQ(out().source, Source::none);
}

TEST_F(ArbiterTest, HealthAndAuthorizationAreBothRequired)
{
  auth(1, Source::navigation);
  zero();
  advance(40);
  health();
  auth(1, Source::navigation);
  arbiter.command(time, Source::navigation, cmd());
  EXPECT_EQ(out().state, State::locked);
  zero();
}

TEST_F(ArbiterTest, ParkingConfirmsStandstillWithoutGrantingAnyMotionSource)
{
  park();
  for (const auto source : {Source::navigation, Source::vision, Source::teleop}) {
    const auto epoch = static_cast<uint64_t>(source);
    auth(epoch, source);
    advance(10);
    park();
    arbiter.command(time, source, cmd(epoch));
    const auto state = out();
    EXPECT_TRUE(state.health_fresh);
    EXPECT_TRUE(state.standstill);
    EXPECT_FALSE(state.drive_healthy);
    EXPECT_EQ(state.state, State::locked);
    EXPECT_EQ(state.source, Source::none);
    EXPECT_STREQ(state.reason, "NO_AUTHORIZATION");
    zero();
  }
}

TEST_F(ArbiterTest, ParkingRequiresFreshHealthyStoppedFeedbackAndNoEstop)
{
  park(false);
  EXPECT_FALSE(out().standstill);
  advance(10);
  park(true, false);
  EXPECT_FALSE(out().standstill);
  EXPECT_STREQ(out().reason, "DRIVE_FAULT");
  park();  // Same stamp cannot clear a fault.
  EXPECT_FALSE(out().standstill);
  advance(10);
  park();
  EXPECT_TRUE(out().standstill);
  const auto stamp = time.ros;
  advance(200);
  arbiter.health(time, stamp, true, false, true, 0, false, false, true);
  EXPECT_TRUE(out().standstill);
  advance(50);
  EXPECT_FALSE(out().standstill);
  EXPECT_STREQ(out().reason, "HEALTH_TIMEOUT");
  arbiter.health(time, stamp, true, false, true, 0, false, false, true);
  EXPECT_FALSE(out().standstill);
  park();
  EXPECT_TRUE(out().standstill);
  advance(10);
  arbiter.health(time, time.ros, true, true, true, 1, false, false, true);
  EXPECT_FALSE(out().standstill);
  advance(10);
  park();
  EXPECT_TRUE(out().estop_latched);
  EXPECT_FALSE(out().standstill);
  EXPECT_STREQ(out().reason, "ESTOP_LATCHED");
}

TEST_F(ArbiterTest, ParkingConfirmationCannotSurviveModeConflictOrBeRestoredByReplay)
{
  park();
  ASSERT_TRUE(out().standstill);
  park(false);
  EXPECT_FALSE(out().standstill);
  EXPECT_STREQ(out().reason, "NO_AUTHORIZATION");
  park();
  EXPECT_FALSE(out().standstill);
  advance(10);
  park();
  advance(10);
  arbiter.health(time, time.ros, true, false, true, 0, false);  // Manual
  EXPECT_FALSE(out().standstill);
  advance(10);
  arbiter.health(time, time.ros, true, false, true, 0, true, false, true);
  EXPECT_FALSE(out().standstill);
  EXPECT_FALSE(out().drive_healthy);
}

TEST_F(ArbiterTest, ParkingDoesNotBypassPausedClockTimeoutOrAppStop)
{
  park();
  EXPECT_TRUE(out().standstill);
  time.steady += 250 * ms;
  park();
  EXPECT_FALSE(out().health_fresh);
  EXPECT_FALSE(out().standstill);
  advance(10);
  park();
  ASSERT_TRUE(out().standstill);
  ASSERT_EQ(arbiter.set_soft_estop(time, true, out().estop_generation), nullptr);
  advance(10);
  arbiter.health(time, time.ros, true, false, true, 0, false, true, true);
  EXPECT_TRUE(out().estop_latched);
  EXPECT_FALSE(out().standstill);
  zero();
}

TEST_F(ArbiterTest, ParkingRevokesDrivingAndCannotCountTowardsAutomaticHandoff)
{
  arm(Source::navigation, 1);
  advance(1);
  arbiter.command(time, Source::navigation, cmd());
  ASSERT_EQ(out().state, State::driving);
  advance(10);
  park();
  zero();
  EXPECT_TRUE(out().standstill);
  EXPECT_EQ(out().source, Source::none);
  auth(2, Source::teleop);
  advance(180);
  park();
  advance(10);
  health();
  auth(2, Source::teleop);
  EXPECT_EQ(out().state, State::locked);
  auth(3, Source::teleop);
  EXPECT_EQ(out().state, State::waiting_for_stop);
  advance(10);
  health();
  EXPECT_EQ(out().state, State::waiting_for_stop);
  zero();
  advance(150);
  health();
  EXPECT_EQ(out().state, State::waiting_for_command);
}

TEST_F(ArbiterTest, CheckedResetCannotClearANewerStop)
{
  health(true, true);
  const auto first = out().estop_generation;
  ASSERT_NE(first, 0u);
  EXPECT_STREQ(arbiter.reset_estop_checked(time, first), "ESTOP_ACTIVE");
  advance(20);
  health();
  advance(20);
  health(true, true);
  advance(20);
  health();
  const auto later = out().estop_generation;
  ASSERT_GT(later, first);
  EXPECT_STREQ(arbiter.reset_estop_checked(time, first), "STALE_REVISION");
  EXPECT_TRUE(out().estop_latched);
  EXPECT_EQ(arbiter.reset_estop_checked(time, later), nullptr);
  EXPECT_FALSE(out().estop_latched);
  EXPECT_EQ(out().state, State::locked);
  zero();
}

TEST_F(ArbiterTest, SwitchRequiresPostZeroWheelReportsAndOldSourceTermination)
{
  arm(Source::navigation, 1);
  advance(1);
  arbiter.command(time, Source::navigation, cmd());
  EXPECT_EQ(out().velocity.forward, 2.0);
  EXPECT_DOUBLE_EQ(out().velocity.yaw, 3.0);
  advance(1);
  auth(2, Source::teleop, false);
  zero();
  advance(20);
  health();
  advance(150);
  EXPECT_EQ(out().state, State::waiting_for_stop);
  health();
  EXPECT_EQ(out().state, State::waiting_for_stop);
  auth(2, Source::teleop);
  EXPECT_EQ(out().state, State::waiting_for_command);
  advance(1);
  arbiter.command(time, Source::navigation, cmd());
  zero();
  arbiter.command(time, Source::teleop, cmd(2));
  EXPECT_DOUBLE_EQ(out().velocity.forward, 2.0);
}

TEST_F(ArbiterTest, VisionPassesThroughAndRejectsOldEpochSequenceAndTimestamp)
{
  arm(Source::vision, 5);
  advance(1);
  arbiter.command(time, Source::vision, cmd(4));
  auto old = cmd(5);
  old.stamp -= 20 * ms;
  arbiter.command(time, Source::vision, old);
  zero();
  arbiter.command(time, Source::vision, cmd(5, 10));
  EXPECT_DOUBLE_EQ(out().velocity.forward, 2.0);
  EXPECT_DOUBLE_EQ(out().velocity.yaw, 3.0);
  advance(1);
  auto reverse = cmd(5, 10);
  reverse.twist[0] = -1;
  arbiter.command(time, Source::vision, reverse);
  EXPECT_DOUBLE_EQ(out().velocity.forward, 2.0);
  reverse.sequence = 11;
  arbiter.command(time, Source::vision, reverse);
  EXPECT_DOUBLE_EQ(out().velocity.forward, -1.0);
}

TEST_F(ArbiterTest, DeadmanRevokesTeleopAndSameEpochCannotRearm)
{
  arm(Source::teleop, 1);
  advance(1);
  arbiter.command(time, Source::teleop, cmd(1));
  EXPECT_DOUBLE_EQ(out().velocity.yaw, 3.0);
  advance(1);
  auto released = cmd(1, 2);
  released.deadman = false;
  arbiter.command(time, Source::teleop, released);
  EXPECT_EQ(out().state, State::locked);
  EXPECT_STREQ(out().reason, "INVALID_COMMAND_OR_DEADMAN_RELEASED");
  zero();
  advance(1);
  auth(1, Source::teleop);
  arbiter.command(time, Source::teleop, cmd(1, 3));
  zero();
  EXPECT_EQ(out().state, State::locked);
}

TEST_F(ArbiterTest, OnlyAuthorizedSourceCanDriveAndRevocationDiscardsOldCommands)
{
  arm(Source::teleop, 1);
  advance(1);
  arbiter.command(time, Source::navigation, cmd());
  arbiter.command(time, Source::vision, cmd(1));
  zero();
  arbiter.command(time, Source::teleop, cmd(1));
  EXPECT_EQ(out().state, State::driving);
  EXPECT_DOUBLE_EQ(out().velocity.forward, 2.0);
  advance(1);
  auth(2, Source::none);
  zero();
  EXPECT_EQ(out().epoch, 2u);
  advance(1);
  auth(1, Source::teleop);
  arbiter.command(time, Source::teleop, cmd(1, 2));
  arbiter.command(time, Source::vision, cmd(2));
  arbiter.command(time, Source::navigation, cmd());
  EXPECT_EQ(out().state, State::locked);
  zero();
  advance(1);
  arm(Source::vision, 3);
  advance(1);
  arbiter.command(time, Source::teleop, cmd(1, 3));
  arbiter.command(time, Source::vision, cmd(2));
  zero();
  arbiter.command(time, Source::vision, cmd(3));
  EXPECT_DOUBLE_EQ(out().velocity.forward, 2.0);
}

TEST_F(ArbiterTest, InvalidAndExpiredCommandsCannotDrive)
{
  arm(Source::navigation, 1);
  advance(1);
  auto bad = cmd();
  bad.stamp += 26 * ms;
  arbiter.command(time, Source::navigation, bad);
  zero();
  bad = cmd();
  bad.twist[5] = std::numeric_limits<double>::quiet_NaN();
  arbiter.command(time, Source::navigation, bad);
  EXPECT_EQ(out().state, State::locked);
  advance(1);
  arm(Source::navigation, 2);
  advance(1);
  arbiter.command(time, Source::navigation, cmd());
  EXPECT_EQ(out().state, State::driving);
  advance(100);
  health(false);
  auth(2, Source::navigation);
  advance(100);
  zero();
  EXPECT_EQ(std::string_view(out().reason), "COMMAND_TIMEOUT");
}

TEST_F(ArbiterTest, NavigationAllowsLateFirstCommandButKeepsRuntimeDeadline)
{
  arm(Source::navigation, 1);
  const auto armed = time.ros;
  for (int i = 0; i < 49; ++i) {
    refresh(Source::navigation, 100);
    ASSERT_EQ(out().state, State::waiting_for_command);
    zero();
  }
  auto rejected = cmd();
  rejected.stamp = armed;
  arbiter.command(time, Source::navigation, rejected);
  rejected.stamp = time.ros - 200 * ms;
  arbiter.command(time, Source::navigation, rejected);
  ASSERT_EQ(out().state, State::waiting_for_command);
  refresh(Source::navigation, 99);
  arbiter.command(time, Source::navigation, cmd());
  EXPECT_EQ(out().state, State::driving);
  refresh(Source::navigation, 100);
  refresh(Source::navigation, 99);
  EXPECT_EQ(out().state, State::driving);
  advance(1);
  EXPECT_EQ(out().state, State::locked);
  EXPECT_STREQ(out().reason, "COMMAND_TIMEOUT");
  zero();
}

TEST_F(ArbiterTest, NavigationRecoversFromAnExplicitStopAfterFreshStandstill)
{
  arm(Source::navigation, 1);
  refresh(Source::navigation, 10);
  arbiter.command(time, Source::navigation, cmd());
  auto stopped_command = cmd();
  refresh(Source::navigation, 10);
  stopped_command.stamp = time.ros;
  stopped_command.twist = {};
  arbiter.command(time, Source::navigation, stopped_command);
  zero();

  refresh(Source::navigation, 100);
  advance(100);
  health(false);
  auth(1, Source::navigation);
  EXPECT_EQ(out().source, Source::navigation);
  EXPECT_EQ(out().state, State::waiting_for_stop);
  arbiter.command(time, Source::navigation, stopped_command, NavigationCommand::recovery);
  zero();

  refresh(Source::navigation, 20);
  refresh(Source::navigation, 100);
  refresh(Source::navigation, 50);
  ASSERT_EQ(out().state, State::waiting_for_command);
  arbiter.command(time, Source::navigation, stopped_command);
  zero();

  refresh(Source::navigation, 40);
  stopped_command.stamp = time.ros;
  arbiter.command(time, Source::navigation, stopped_command, NavigationCommand::recovery);
  EXPECT_EQ(out().state, State::waiting_for_command);
  auto reverse = cmd();
  reverse.twist = {-0.06, 0, 0, 0, 0, 0};
  arbiter.command(time, Source::navigation, reverse, NavigationCommand::recovery);
  EXPECT_DOUBLE_EQ(out().velocity.forward, -0.06);
  refresh(Source::navigation, 120);
  refresh(Source::navigation, 80);
  EXPECT_STREQ(out().reason, "COMMAND_TIMEOUT");
  zero();
}

TEST_F(ArbiterTest, NavigationStopCannotKeepAuthorizationIndefinitely)
{
  arm(Source::navigation, 1);
  refresh(Source::navigation, 10);
  auto stopped_command = cmd();
  stopped_command.twist = {};
  arbiter.command(time, Source::navigation, stopped_command);
  for (int i = 0; i < 59; ++i) {
    refresh(Source::navigation, 100);
    EXPECT_EQ(out().source, Source::navigation);
    zero();
  }
  refresh(Source::navigation, 100);
  EXPECT_STREQ(out().reason, "NAVIGATION_STOP_TIMEOUT");
  zero();
}

TEST_F(ArbiterTest, NavigationRetreatOnlyAcceptsTheGuardedStream)
{
  arm(Source::navigation, 1);
  refresh(Source::navigation, 20);
  auto reverse = cmd();
  reverse.twist = {-0.05, 0, 0, 0, 0, 0};
  arbiter.command(time, Source::navigation, reverse);
  EXPECT_STREQ(out().reason, "UNGUARDED_NAVIGATION_REVERSE");
  zero();

  arm(Source::navigation, 2);
  advance(20);
  health();
  reverse.stamp = time.ros;
  arbiter.command(time, Source::navigation, reverse, NavigationCommand::recovery);
  ASSERT_DOUBLE_EQ(out().velocity.forward, -0.05);

  advance(20);
  health(false);
  arbiter.command(time, Source::navigation, cmd());
  EXPECT_DOUBLE_EQ(out().velocity.forward, -0.05);
  auto stop = cmd();
  stop.twist = {};
  arbiter.command(time, Source::navigation, stop, NavigationCommand::recovery);
  EXPECT_EQ(out().source, Source::navigation);
  EXPECT_EQ(out().state, State::waiting_for_stop);
  zero();

  advance(20);
  health(false, true);
  EXPECT_TRUE(out().estop_latched);
  EXPECT_EQ(out().source, Source::none);
  zero();
}

TEST_F(ArbiterTest, GuardedArcMayReverseAfterZeroWithoutAStandstillDwell)
{
  arm(Source::navigation, 1);
  const auto apply = [&](double linear, double yaw) {
      advance(20);
      health(false);
      auto input = cmd();
      input.twist = {linear, 0, 0, 0, 0, yaw};
      arbiter.command(time, Source::navigation, input, NavigationCommand::planned);
    };
  apply(0.08, 0.2);
  EXPECT_DOUBLE_EQ(out().velocity.forward, 0.08);
  apply(0.0, 0.0);
  zero();
  apply(-0.10, 0.35);
  EXPECT_DOUBLE_EQ(out().velocity.forward, -0.10);
  EXPECT_DOUBLE_EQ(out().velocity.yaw, 0.35);
  apply(0.08, 0.0);
  EXPECT_STREQ(out().reason, "NAVIGATION_DIRECTION_CHANGE_WITHOUT_ZERO");
  zero();
}

TEST_F(ArbiterTest, GuardedReverseIsBoundedAndStillHonorsEstop)
{
  arm(Source::navigation, 1);
  advance(20);
  auto reverse = cmd();
  reverse.twist = {-0.13, 0, 0, 0, 0, 0.2};
  arbiter.command(time, Source::navigation, reverse, NavigationCommand::planned);
  EXPECT_STREQ(out().reason, "INVALID_PLANNED_NAVIGATION_REVERSE");
  zero();

  arm(Source::navigation, 2);
  advance(20);
  reverse.stamp = time.ros;
  reverse.twist[0] = -0.12;
  arbiter.command(time, Source::navigation, reverse, NavigationCommand::planned);
  ASSERT_DOUBLE_EQ(out().velocity.forward, -0.12);
  advance(20);
  health(false, true);
  EXPECT_TRUE(out().estop_latched);
  zero();
}

TEST_F(ArbiterTest, StraightRecoverySharesTheNavigationCeilingAndRejectsTurning)
{
  arbiter = Arbiter{{250 * ms, 250 * ms, 200 * ms, 25 * ms, 150 * ms,
    5000 * ms, 5000 * ms,
    0.60, 1.0}};
  const auto apply = [&](double speed, double yaw) {
      advance(20);
      health();
      auto reverse = cmd();
      reverse.twist = {speed, 0, 0, 0, 0, yaw};
      arbiter.command(time, Source::navigation, reverse, NavigationCommand::recovery);
    };
  arm(Source::navigation, 1);
  apply(-0.60, 0.0);
  EXPECT_DOUBLE_EQ(out().velocity.forward, -0.60);
  apply(-0.601, 0.0);
  EXPECT_STREQ(out().reason, "INVALID_NAVIGATION_RETREAT");
  zero();
  arm(Source::navigation, 2);
  apply(-0.10, 0.01);
  EXPECT_STREQ(out().reason, "INVALID_NAVIGATION_RETREAT");
  zero();
}

TEST_F(ArbiterTest, ConfiguredNavigationSpeedPreservesTheGuardedReverseBoundary)
{
  arbiter = Arbiter{{250 * ms, 250 * ms, 200 * ms, 25 * ms, 150 * ms,
    5000 * ms, 5000 * ms,
    0.60, 2.0}};
  arm(Source::navigation, 1);
  advance(20);
  auto reverse = cmd();
  reverse.twist = {-0.60, 0, 0, 0, 0, -2.0};
  arbiter.command(time, Source::navigation, reverse, NavigationCommand::planned);
  EXPECT_DOUBLE_EQ(out().velocity.forward, -0.60);
  EXPECT_DOUBLE_EQ(out().velocity.yaw, -2.0);
  advance(20);
  reverse.stamp = time.ros;
  reverse.twist[0] = -0.61;
  arbiter.command(time, Source::navigation, reverse, NavigationCommand::planned);
  EXPECT_STREQ(out().reason, "INVALID_PLANNED_NAVIGATION_REVERSE");
  zero();
}

TEST_F(ArbiterTest, VisionFirstTimeoutIsNotExtendedByAuthorizationOrInvalidEpoch)
{
  arm(Source::vision, 1);
  for (int i = 0; i < 49; ++i) {
    refresh(Source::vision, 100);
    arbiter.command(time, Source::vision, cmd(2));
    ASSERT_EQ(out().state, State::waiting_for_command);
    zero();
  }
  refresh(Source::vision, 99);
  EXPECT_EQ(out().state, State::waiting_for_command);
  advance(1);
  arbiter.command(time, Source::vision, cmd(1));
  EXPECT_STREQ(out().reason, "FIRST_COMMAND_TIMEOUT");
  advance(1);
  auth(1, Source::vision);
  arbiter.command(time, Source::vision, cmd(1));
  EXPECT_EQ(out().state, State::locked);
  zero();
}

TEST_F(ArbiterTest, TeleopStillTimesOutBeforeFirstCommandAt200Ms)
{
  arm(Source::teleop, 1);
  refresh(Source::teleop, 100);
  refresh(Source::teleop, 99);
  EXPECT_EQ(out().state, State::waiting_for_command);
  advance(1);
  EXPECT_STREQ(out().reason, "COMMAND_TIMEOUT");
  zero();
}

TEST_F(ArbiterTest, SafetyInterruptsFirstCommandWait)
{
  arm(Source::vision, 1);
  refresh(Source::vision, 120);
  refresh(Source::vision, 120);
  advance(1);
  health(false, false, false);
  EXPECT_STREQ(out().reason, "DRIVE_FAULT");
  advance(1);
  arm(Source::navigation, 2);
  auth(3, Source::none);
  EXPECT_STREQ(out().reason, "NO_AUTHORIZATION");
  advance(1);
  arm(Source::navigation, 4);
  EXPECT_EQ(arbiter.set_soft_estop(time, true, out().estop_generation), nullptr);
  EXPECT_STREQ(out().reason, "ESTOP_LATCHED");
  zero();
}

TEST_F(ArbiterTest, AuthorizationAndHealthWatchdogsRevokeEpoch)
{
  arm(Source::navigation, 1);
  for (int i = 0; i < 4; ++i) {
    advance(45);
    health(false);
    arbiter.command(time, Source::navigation, cmd());
  }
  EXPECT_EQ(out().state, State::driving);
  advance(20);
  zero();
  EXPECT_EQ(std::string_view(out().reason), "AUTHORIZATION_TIMEOUT");
  advance(1);
  arm(Source::navigation, 2);
  for (int i = 0; i < 3; ++i) {
    advance(84);
    auth(2, Source::navigation);
    arbiter.command(time, Source::navigation, cmd());
  }
  zero();
  EXPECT_EQ(std::string_view(out().reason), "HEALTH_TIMEOUT");
  advance(1);
  health();
  EXPECT_STREQ(out().reason, "NO_AUTHORIZATION");
  auth(2, Source::navigation);
  arbiter.command(time, Source::navigation, cmd());
  zero();
  EXPECT_EQ(out().state, State::locked);
}

TEST_F(ArbiterTest, EstopRequiresFreshReleasedStandstillExplicitResetAndNewAuthorization)
{
  arm(Source::navigation, 1);
  advance(1);
  arbiter.command(time, Source::navigation, cmd());
  health(false, true);
  EXPECT_TRUE(out().estop_latched);
  EXPECT_FALSE(arbiter.reset_estop(time));
  zero();
  advance(1);
  health(true);
  auth(2, Source::navigation);
  zero();
  EXPECT_TRUE(out().estop_latched);
  const auto before_reset = time.ros;
  EXPECT_TRUE(arbiter.reset_estop(time));
  advance(1);
  auth(2, Source::navigation);
  zero();
  EXPECT_EQ(out().state, State::locked);
  advance(1);
  arbiter.authorize(time, before_reset, 3, Source::navigation, true);
  EXPECT_EQ(out().state, State::locked);
  EXPECT_EQ(out().epoch, 2u);
  arm(Source::navigation, 3);
  arbiter.command(time, Source::navigation, cmd());
  zero();
  advance(1);
  arbiter.command(time, Source::navigation, cmd());
  EXPECT_EQ(out().state, State::driving);
}

TEST_F(ArbiterTest, ClockRewindAndDriveFaultFailClosed)
{
  arm(Source::navigation, 1);
  advance(1);
  arbiter.command(time, Source::navigation, cmd());
  health(false, false, false);
  zero();
  EXPECT_EQ(std::string_view(out().reason), "DRIVE_FAULT");
  advance(1);
  arm(Source::navigation, 2);
  advance(1);
  arbiter.command(time, Source::navigation, cmd());
  EXPECT_EQ(out().state, State::driving);
  time.ros -= 50 * ms;
  zero();
  EXPECT_EQ(out().state, State::locked);
}

TEST_F(ArbiterTest, FreshHealthyFeedbackClearsResolvedDriveFeedbackReasons)
{
  health(true, false, false);
  EXPECT_STREQ(out().reason, "DRIVE_FAULT");
  advance(20);
  // A repeated sample cannot clear the fault, even if marked healthy.
  arbiter.health(time, time.ros - 20 * ms, true, false, true);
  EXPECT_STREQ(out().reason, "DRIVE_FAULT");
  health();
  const auto recovered = out();
  EXPECT_TRUE(recovered.drive_healthy);
  EXPECT_TRUE(recovered.health_fresh);
  EXPECT_TRUE(recovered.standstill);
  EXPECT_EQ(recovered.source, Source::none);
  EXPECT_EQ(recovered.state, State::locked);
  EXPECT_STREQ(recovered.reason, "NO_AUTHORIZATION");
  zero();
  advance(20);
  health(true, false, false);
  EXPECT_STREQ(out().reason, "DRIVE_FAULT");
  advance(260);
  EXPECT_STREQ(out().reason, "HEALTH_TIMEOUT");
  arbiter.health(time, time.ros - 260 * ms, true, false, true);
  EXPECT_STREQ(out().reason, "HEALTH_TIMEOUT");
  health();
  EXPECT_STREQ(out().reason, "NO_AUTHORIZATION");
  EXPECT_EQ(out().state, State::locked);
  EXPECT_EQ(out().source, Source::none);
  zero();
}

TEST_F(ArbiterTest, DriveRecoveryCannotRestoreOldCommandsOrAuthorization)
{
  arm(Source::teleop, 7);
  advance(1);
  arbiter.command(time, Source::teleop, cmd(7));
  ASSERT_EQ(out().state, State::driving);
  advance(20);
  health(false, false, false);
  ASSERT_STREQ(out().reason, "DRIVE_FAULT");
  advance(20);
  health(false);
  auth(7, Source::teleop);
  arbiter.command(time, Source::teleop, cmd(7, 2));
  EXPECT_STREQ(out().reason, "NO_AUTHORIZATION");
  EXPECT_FALSE(out().standstill);
  EXPECT_EQ(out().epoch, 7u);
  EXPECT_EQ(out().state, State::locked);
  EXPECT_EQ(out().source, Source::none);
  zero();
  advance(20);
  auth(8, Source::teleop);
  EXPECT_EQ(out().state, State::waiting_for_stop);
  zero();
}

TEST_F(ArbiterTest, DriveRecoveryDoesNotMaskEstopOrResetReason)
{
  health(true, false, false);
  advance(20);
  health(true, true, false);
  advance(20);
  health();
  EXPECT_TRUE(out().estop_latched);
  EXPECT_STREQ(out().reason, "ESTOP_LATCHED");
  ASSERT_TRUE(arbiter.reset_estop(time));
  advance(20);
  health();
  EXPECT_STREQ(out().reason, "ESTOP_RESET_WAITING_FOR_NEW_AUTHORIZATION");
  zero();
}

TEST_F(ArbiterTest, CheckedAppResetIsAtomicAndCannotClearActiveChassis)
{
  health();
  ASSERT_EQ(arbiter.set_soft_estop(time, true, 0), nullptr);
  auto first = out().estop_generation;
  EXPECT_STREQ(arbiter.reset_estop_checked(time, first), "ESTOP_ACTIVE");
  advance(10);
  health(true, true);
  EXPECT_STREQ(arbiter.reset_estop_checked(time, out().estop_generation, true), "ESTOP_ACTIVE");
  advance(10);
  health(false);
  EXPECT_STREQ(arbiter.reset_estop_checked(time, first, true), "STALE_REVISION");
  EXPECT_STREQ(arbiter.reset_estop_checked(time, out().estop_generation, true), "WAITING_FOR_STANDSTILL");
  EXPECT_TRUE(arbiter.soft_estop());
  advance(10);
  health();
  EXPECT_EQ(arbiter.reset_estop_checked(time, out().estop_generation, true), nullptr);
  EXPECT_FALSE(arbiter.soft_estop());
  EXPECT_FALSE(out().estop_latched);
  EXPECT_EQ(out().source, Source::none);
  zero();
}

TEST_F(ArbiterTest, LocalLatchDoesNotFollowSelectorOrReconnect)
{
  for (bool disconnect : {false, true}) {
    advance(10);
    arbiter.health(time, time.ros, true, true, true, 1, false, false, false);
    advance(disconnect ? 500 : 10);
    arbiter.health(time, time.ros, true, false, true, 0, false, true, !disconnect);
    EXPECT_TRUE(out().estop_latched);
    advance(10);
    arbiter.health(time, time.ros, true, false, true, 0, false, true, false);
    EXPECT_TRUE(out().estop_latched);
    ASSERT_TRUE(arbiter.reset_estop(time));
  }
}

TEST_F(ArbiterTest, NewPressInvalidatesOldReset)
{
  health();
  ASSERT_EQ(arbiter.set_soft_estop(time, true, 0), nullptr);
  const auto old = out().estop_generation;
  ASSERT_EQ(arbiter.set_soft_estop(time, true, old), nullptr);
  EXPECT_GT(out().estop_generation, old);
  EXPECT_STREQ(arbiter.reset_estop_checked(time, old, true), "STALE_REVISION");
  EXPECT_TRUE(arbiter.soft_estop());
  zero();
}

TEST_F(ArbiterTest, OnlyLocalStopCanAcceptConfirmedLocalRelease)
{
  auto local = [&](bool active, bool ack) {
      advance(10);
      arbiter.health(time, time.ros, true, active, true, active ? 1 : 0, false, ack);
    };
  local(true, false);
  local(false, false);
  EXPECT_TRUE(out().estop_latched);
  local(false, true);
  EXPECT_FALSE(out().estop_latched);
  EXPECT_FALSE(out().drive_healthy);
  advance(10);
  health(true, true);
  local(false, false);
  local(false, true);
  EXPECT_TRUE(out().estop_latched);
  EXPECT_EQ(arbiter.reset_estop_checked(time, out().estop_generation), nullptr);
  auth(100, Source::navigation);
  zero();
}
}
