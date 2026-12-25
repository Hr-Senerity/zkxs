#include "far_sweep.hpp"
#include "retreat_limits.hpp"
#include "ordered_path.hpp"
#include <limits>
#include <gtest/gtest.h>
#include <numbers>

using aether_mppi_planner::OrderedPath;
using Path = nav_msgs::msg::Path;
using Pose = geometry_msgs::msg::PoseStamped;

static Pose at(double x, double y)
{
  Pose p;
  p.header.frame_id = "map";
  p.pose.position.x = x;
  p.pose.position.y = y;
  p.pose.orientation.w = 1.;
  return p;
}

static Path circle()
{
  Path p;
  p.header.frame_id = "map";
  for (int i = 0; i <= 36; ++i) {
    const double a = i * std::numbers::pi / 18.;
    p.poses.push_back(at(0.45 * std::cos(a), 0.45 * std::sin(a)));
  }
  return p;
}

TEST(OrderedPath, TerminalPoseAtStartDoesNotFinishClosedRoute)
{
  OrderedPath p;
  const auto path = circle();
  p.set(path);
  for (int tick = 0; tick < 300; ++tick) {
    const auto window = p.window(path.poses.back());
    EXPECT_GT(p.remaining(), 2.80);
    EXPECT_LT(window.poses.size(), 15u);
  }
  for (const auto & q : path.poses) {
    p.window(q);
  }
  EXPECT_NEAR(p.remaining(), 0., 1e-6);
  p.set(path);
  EXPECT_GT(p.remaining(), 2.80);
}

TEST(OrderedPath, CrossingDoesNotJumpToLaterLeg)
{
  Path path;
  path.header.frame_id = "map";
  path.poses = {at(0.,0.), at(0.5,0.), at(0.5,0.5), at(0.,0.), at(0.,-0.5)};
  OrderedPath p;
  p.set(path);
  for (int i = 0; i < 20; ++i) {
    p.window(at(0., 0.));
  }
  EXPECT_GT(p.remaining(), 2.);
}

TEST(OrderedPath, SparseSegmentsRepeatedPositionsAndNewGoal)
{
  Path path;
  path.header.frame_id = "map";
  path.poses = {at(0., 0.), at(0., 0.), at(2., 0.)};
  OrderedPath p;
  p.set(path);
  for (int i = 0; i < 20; ++i) {
    const auto window = p.window(at(i * 0.1, 0.));
    ASSERT_GE(window.poses.size(), 2u);
    EXPECT_LE(window.poses[1].pose.position.x - window.poses[0].pose.position.x, 0.101);
    EXPECT_LE(window.poses.back().pose.position.x - i * 0.1, 0.851);
    EXPECT_NEAR(p.remaining(), 2. - i * 0.1, 1e-6);
  }
  path.poses = {at(2., 0.)};
  p.set(path);
  EXPECT_EQ(p.window(at(2., 0.)).poses.size(), 1u);
  EXPECT_EQ(p.remaining(), 0.);
}

TEST(OrderedPath, RevalidatedManeuverKeepsProgressButChangedRouteStartsOver)
{
  OrderedPath p;
  Path path;
  path.header.frame_id = "map";
  for (int i = 0; i <= 80; ++i) {path.poses.push_back(at(0.01 * i, 0.));}
  p.set(path);
  for (int i = 0; i <= 55; ++i) {p.window(path.poses[i]);}
  path.header.stamp.sec = 42;
  for (auto & pose : path.poses) {pose.header = path.header;}
  p.set(path);
  const auto window = p.window(at(0.56, 0.));
  EXPECT_EQ(window.header.stamp.sec, 42);
  EXPECT_NEAR(window.poses.front().pose.position.x, 0.56, 1e-6);
  EXPECT_NEAR(p.remaining(), 0.24, 1e-6);
  path.poses[60].pose.position.y = 0.01;
  p.set(path);
  EXPECT_GT(p.remaining(), 0.80);
}

TEST(OrderedPath, RejectInvalidInput)
{
  OrderedPath p;
  EXPECT_THROW(p.set(Path{}), nav2_core::InvalidPath);
  auto path = circle();
  p.set(path);
  EXPECT_THROW(p.window(Pose{}), nav2_core::ControllerTFError);
  path.poses.front().pose.position.x = std::numeric_limits<double>::quiet_NaN();
  EXPECT_THROW(p.set(path), nav2_core::InvalidPath);
}

TEST(RetreatLimits, CeilingAndBraking)
{
  using namespace aether_dwb_hot::retreat;
  EXPECT_DOUBLE_EQ(speedLimit(1.), .12);
  EXPECT_NEAR(stopDistance(.60), .90, 1e-9);
  EXPECT_GT(speedLimit(.18), .06);
  EXPECT_DOUBLE_EQ(speedLimit(.18), .12);
  EXPECT_DOUBLE_EQ(straight_ceiling, .06);
  EXPECT_NEAR(stopDistance(speedLimit(.05)), .05, 1e-9);
  EXPECT_NEAR(commandLimit(.18, 0., 1. / 15.), .02, 1e-9);
  EXPECT_NEAR(commandLimit(.18, 0., .1), .03, 1e-9);
  EXPECT_DOUBLE_EQ(commandLimit(.18, .6, .1), speedLimit(.18));
  EXPECT_DOUBLE_EQ(commandLimit(.9, .6, 0.), 0.);
  EXPECT_DOUBLE_EQ(commandLimit(1., .6, .1), .12);
  EXPECT_NEAR(aether_mppi_planner::sweepTime(.06, 0.), 1., 1e-9);
  EXPECT_EQ(speedLimit(-.01), 0.);
  EXPECT_EQ(speedLimit(std::numeric_limits<double>::quiet_NaN()), 0.);
  for (int mm = 0; mm <= 1000; ++mm) {
    const auto remaining = mm / 1000.;
    const auto speed = speedLimit(remaining);
    EXPECT_LE(speed, .12);
    EXPECT_LE(stopDistance(speed), remaining + 1e-9);
  }
}

TEST(OrderedPath, ShortExitOnlyOnceOnSameMapAndPosition)
{
  using aether_mppi_planner::ShortExit;
  auto map = std::make_shared<int>();
  ShortExit::stopped(map, -.12, 0.);
  EXPECT_FALSE(ShortExit::consume(std::make_shared<int>(), -.12, 0.));
  EXPECT_TRUE(ShortExit::consume(map, -.12, .005));
  EXPECT_FALSE(ShortExit::consume(map, -.12, .005));
  ShortExit::stopped(map, -.12, 0.);
  EXPECT_FALSE(ShortExit::consume(map, 0., 0.));
}

TEST(OrderedPath, ExplicitInitialPivotMustAlignWithDeparture)
{
  Path path;
  path.header.frame_id = "map";
  for (const double yaw : {0., -.2, -.4, -.6, -.8}) {
    auto p = at(0., 0.);
    p.pose.orientation.z = std::sin(yaw * .5);
    p.pose.orientation.w = std::cos(yaw * .5);
    path.poses.push_back(p);
  }
  OrderedPath route;
  path.poses.push_back(at(.2, -.2));
  route.set(path);
  ASSERT_TRUE(route.initialPivot());
  EXPECT_NEAR(*route.initialPivot(), -.8, 1.e-6);
  path.poses.back() = at(.2, .2);
  route.set(path);
  EXPECT_FALSE(route.initialPivot());
  route.set(circle());
  EXPECT_FALSE(route.initialPivot());
}

#include "aether_dwb_hot/track_body.hpp"
namespace
{
struct Corner {double x, y;};
using Corners = std::vector<Corner>;
using aether_dwb_hot::body::Envelope;
const Corners track{{.27,.185},{.27,-.185},{-.27,-.185},{-.27,.185}};
}

TEST(TrackBody, VehiclePaddingAppliedOnce)
{
  const auto b = Envelope::from(track, .05);
  EXPECT_TRUE(b.intrudes(.320, .235));
  EXPECT_TRUE(b.intrudes(-.320, -.235));
  EXPECT_FALSE(b.intrudes(.321, 0.));
  EXPECT_FALSE(b.intrudes(0., -.236));
  EXPECT_FALSE(b.intrudes(-.370, 0.));
  EXPECT_TRUE(b.intrudes(-.370, 0., .10));
  EXPECT_FALSE(b.matches(track));
  EXPECT_TRUE(b.matches(Corners{{.32,.235},{.32,-.235},{-.32,-.235},{-.32,.235}}));
}

TEST(TrackBody, AsymmetricVehicleIndependentOfTrack)
{
  const Corners other{{.245,.2},{.245,-.22},{-.29,-.22},{-.29,.2}};
  const auto b = Envelope::from(other, .03);
  EXPECT_TRUE(b.intrudes(.275, -.250));
  EXPECT_FALSE(b.intrudes(.276, -.250));
  EXPECT_TRUE(b.matches(Corners{{.275,.23},{.275,-.25},{-.32,-.25},{-.32,.23}}));
  EXPECT_FALSE(Envelope::from(track, .05).intrudes(0., -.25));
}

TEST(TrackBody, RejectsInvalidConfiguration)
{
  EXPECT_THROW(Envelope::from(Corners{}, .05), std::invalid_argument);
  EXPECT_THROW(Envelope::from(track, -.01), std::invalid_argument);
  EXPECT_THROW(Envelope::from(track, std::numeric_limits<double>::quiet_NaN()), std::invalid_argument);
  auto v = track;
  v[1] = v[0];
  EXPECT_THROW(Envelope::from(v, .05), std::invalid_argument);
  v = track;
  std::swap(v[1], v[2]);
  EXPECT_THROW(Envelope::from(v, .05), std::invalid_argument);
  v = track;
  v[0].x = .15;
  EXPECT_THROW(Envelope::from(v, .05), std::invalid_argument);
  v = track;
  v[0].x = std::numeric_limits<double>::infinity();
  EXPECT_THROW(Envelope::from(v, .05), std::invalid_argument);
}

TEST(LidarReturns, PhysicalRangeIsIndependentOfCostmapRadius)
{
  using aether_dwb_hot::body::usableReturn;
  EXPECT_FALSE(usableReturn(0.));
  EXPECT_FALSE(usableReturn(-1.));
  EXPECT_FALSE(usableReturn(std::numeric_limits<double>::quiet_NaN()));
  EXPECT_FALSE(usableReturn(std::numeric_limits<double>::infinity()));
  EXPECT_TRUE(usableReturn(.01));
  EXPECT_TRUE(usableReturn(8. * 8.));
  EXPECT_TRUE(usableReturn(20. * 20.));
  EXPECT_TRUE(usableReturn(60. * 60.));
  EXPECT_TRUE(usableReturn(60.05 * 60.05));
  EXPECT_FALSE(usableReturn(60.06 * 60.06));
  EXPECT_FALSE(usableReturn(61. * 61.));
}

TEST(LidarReturns, FarRayMustObserveTheAreaBeingEntered)
{
  const auto shape = Envelope::from(track, .05);
  aether_mppi_planner::FarSweep scan;
  scan.reset(-.005, 0., .33);
  for (int i = 0; i < 720; ++i) {
    const double a = i * std::numbers::pi / 360.;
    scan.observe(20. * std::cos(a), 20. * std::sin(a), 0.);
  }
  EXPECT_TRUE(scan.covers(shape, .60, 0., 0.));
  EXPECT_TRUE(scan.covers(shape, .31, -.07, -.38));
  EXPECT_TRUE(scan.covers(shape, 0., 0., .7));
  scan.reset(-.005, 0., .33);
  EXPECT_FALSE(scan.covers(shape, .1, 0., 0.));
  scan.observe(-20., 0., 0.);
  EXPECT_FALSE(scan.covers(shape, .1, 0., 0.));
  for (int i = -140; i <= 140; ++i) {
    const double a = i * std::numbers::pi / 360.;
    scan.observe(20. * std::cos(a), 20. * std::sin(a), 20.);
  }
  EXPECT_FALSE(scan.covers(shape, .1, 0., 0.));
  for (int i = -140; i <= 140; ++i) {
    const double a = i * std::numbers::pi / 360.;
    if (std::abs(i) > 12) {scan.observe(20. * std::cos(a), 20. * std::sin(a), 0.);}
  }
  EXPECT_FALSE(scan.covers(shape, .1, 0., 0.));
  for (int i = -12; i <= 12; ++i) {
    const double a = i * std::numbers::pi / 360.;
    scan.observe(20. * std::cos(a), 20. * std::sin(a), 0.);
  }
  EXPECT_TRUE(scan.covers(shape, .1, 0., 0.));
  EXPECT_FALSE(scan.covers(shape, 0., 0., -.5));
}

TEST(OrderedPath, SignedHalfTurnMustBeExplicitMonotoneAndAligned)
{
  for (double sign : {-1., 1.}) {
    Path path;
    path.header.frame_id = "map";
    for (int i = 0; i <= 12; ++i) {
      auto pose = at(.49, .11);
      const double yaw = sign * std::numbers::pi * i / 12.;
      pose.pose.orientation.z = std::sin(.5 * yaw);
      pose.pose.orientation.w = std::cos(.5 * yaw);
      path.poses.push_back(pose);
    }
    path.poses.push_back(at(-.28, .11));
    OrderedPath route;
    ASSERT_FALSE(route.set(path));
    path.header.stamp.sec = 123;
    EXPECT_TRUE(route.set(path));
    double rotation = 0.;
    ASSERT_TRUE(route.initialPivot(&rotation));
    EXPECT_NEAR(rotation, sign * std::numbers::pi, 1.e-6);
    path.poses[5] = path.poses[3];
    ASSERT_FALSE(route.set(path));
    EXPECT_FALSE(route.initialPivot());
    path.poses.erase(path.poses.begin()+1, path.poses.end()-1);
    route.set(path);
    EXPECT_FALSE(route.initialPivot());
  }
}
