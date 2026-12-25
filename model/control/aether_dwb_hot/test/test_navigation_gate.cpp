#include "aether_dwb_hot/navigation_gate.hpp"
#include <gtest/gtest.h>

namespace
{
using Gate = aether_dwb_hot::NavigationGate;
using enum Gate::Phase;
using enum Gate::Output;
constexpr auto ms = Gate::ms;

struct GateTest : testing::Test
{
  Gate gate;
  Gate::Tick t{1000 * ms};
  void SetUp() override {gate.reset(t); gate.phase(follow, t, t);}
  Gate::Output send(double x, double y = 0., double yaw = 0., bool arc = false,
    Gate::Phase lane = follow)
  {
    t += ms;
    auto event = gate.phase(lane, t, t);
    if (event != ignore) {return event;}
    return gate.command(lane, t, t, t, x, y, yaw, arc);
  }
};

TEST_F(GateTest, BothChassisForwardAndNoReplay)
{
  EXPECT_EQ(send(.3, .1, -.4), forward);
  EXPECT_EQ(gate.command(follow, t, t, t, .1, 0, 0, false), ignore);
  EXPECT_EQ(gate.phase(follow, t + 50 * ms, t + 50 * ms), ignore);
  EXPECT_EQ(gate.command(follow, t + 500 * ms, t + 500 * ms, t + ms, .1, 0, 0, false), ignore);
  EXPECT_EQ(send(-.02), fault);
  EXPECT_EQ(send(.1), ignore);
}

TEST_F(GateTest, CheckedArcOnly)
{
  EXPECT_EQ(send(-.12, 0, .16, true), forward);
  EXPECT_EQ(send(-.121, 0, 0, true), fault);
  SetUp();
  EXPECT_EQ(send(-.04, .001, 0, true), fault);
  SetUp();
  EXPECT_EQ(send(-.04, 0, .17, true), fault);
  SetUp();
  EXPECT_EQ(send(.1), forward);
  EXPECT_EQ(send(-.04, 0, 0, true), fault);
}

TEST_F(GateTest, StraightRecoveryLimitsAndTimeout)
{
  for (int i = 0; i < 4; ++i) {
    gate.reset(t);
    EXPECT_EQ(send(i == 0 ? .05 : i == 1 ? -.061 : -.04, i == 2 ? .01 : 0,
      i == 3 ? .01 : 0, false, backup), fault);
  }
  gate.reset(t);
  EXPECT_EQ(send(-.06, 0, 0, false, backup), forward);
  EXPECT_EQ(gate.phase(backup, t + 5499 * ms, t + 5499 * ms), ignore);
  EXPECT_EQ(gate.phase(backup, t + 5500 * ms, t + 5500 * ms), fault);
}

TEST_F(GateTest, HandoffRequiresPostZeroDwellAndFreshInput)
{
  EXPECT_EQ(send(.1), forward);
  EXPECT_EQ(send(-.04, 0, 0, false, backup), zero);
  const auto old = t;
  gate.feedback(t, t, true);
  EXPECT_EQ(send(-.04, 0, 0, false, backup), zero);
  gate.feedback(t, t, true);
  t += 149 * ms;
  gate.feedback(t, t, true);
  EXPECT_EQ(send(-.04, 0, 0, false, backup), zero);
  gate.feedback(t, t, true);
  EXPECT_EQ(gate.command(backup, t, t, old, -.04, 0, 0, false), ignore);
  EXPECT_EQ(send(-.04, 0, 0, false, backup), forward);
  EXPECT_EQ(gate.phase(conflict, t, t), fault);
  EXPECT_EQ(send(.1), ignore);
}

TEST_F(GateTest, FaultRequiresNewPhysicalDwell)
{
  EXPECT_EQ(send(.2), forward);
  EXPECT_EQ(gate.phase(conflict, t, t), fault);
  gate.beginStop(t, t);
  gate.feedback(t + ms, t + ms, true);
  gate.feedback(t + 300 * ms, t + 300 * ms, true);
  EXPECT_FALSE(gate.settled(t + 300 * ms));  // feedback interruption
  gate.feedback(t + 450 * ms, t + 450 * ms, true);
  EXPECT_TRUE(gate.settled(t + 450 * ms));
  EXPECT_FALSE(gate.settled(t + 700 * ms));
  EXPECT_EQ(gate.command(follow, t + 451 * ms, t + 451 * ms, t + 451 * ms, .2, 0, 0, false), ignore);
}

TEST_F(GateTest, IdleDoesNotEmitLateZero)
{
  EXPECT_EQ(send(.1), forward);
  EXPECT_EQ(gate.phase(idle, t, t), zero);
  EXPECT_EQ(gate.phase(idle, t + 7000 * ms, t + 7000 * ms), ignore);
}

TEST_F(GateTest, WaitDeadlineDoesNotDriftOrBurst)
{
  for (int i : {0, 59, 100, 251, 300}) {
    EXPECT_EQ(gate.phase(waiting, t + i * ms, t + i * ms), zero);
    EXPECT_EQ(gate.phase(waiting, t + i * ms, t + i * ms), ignore);
  }
}

TEST_F(GateTest, SameLaneAfterHandoffNeedsNewStillFeedback)
{
  EXPECT_EQ(send(.1), forward);
  EXPECT_EQ(gate.phase(idle, t, t), zero);
  EXPECT_EQ(send(.1), zero);
}

TEST_F(GateTest, OnlyProvenWaitCanRefreshZeros)
{
  EXPECT_EQ(send(.1), forward);
  EXPECT_EQ(gate.phase(idle, t, t), zero);
  EXPECT_EQ(gate.phase(idle, t + 50 * ms, t + 50 * ms), ignore);
  for (int i = 51; i < 6000; ++i) {
    EXPECT_EQ(gate.phase(waiting, t + i * ms, t + i * ms), (i - 51) % 50 ? ignore : zero);
  }
  EXPECT_EQ(gate.phase(waiting, t + 6000 * ms, t + 6000 * ms), fault);
  EXPECT_EQ(gate.phase(waiting, t + 6100 * ms, t + 6100 * ms), ignore);
  gate.reset(t + 6200 * ms);
  EXPECT_EQ(gate.command(follow, t, t, t, .2, 0, 0, false), ignore);
}
}
