#include "aether_cost_aware_smac/retreat_window.hpp"
#include <chrono>
#include <initializer_list>
#include <utility>

#include <gtest/gtest.h>

#include "aether_cost_aware_smac/path_cost.hpp"

namespace
{

using aether_cost_aware_smac::acceptsSmoothing;
using aether_cost_aware_smac::Clock;
using aether_cost_aware_smac::measurePath;

nav_msgs::msg::Path path(std::initializer_list<std::pair<double, double>> points)
{
  nav_msgs::msg::Path result;
  for (const auto & point : points) {
    auto & pose = result.poses.emplace_back();
    pose.pose.position.x = point.first;
    pose.pose.position.y = point.second;
  }
  return result;
}

TEST(PathCost, RejectsHigherMaximumEvenWhenShortcutCostsLessOverall)
{
  nav2_costmap_2d::Costmap2D grid(6, 6, 1.0, 0.0, 0.0, 0);
  grid.setCost(2, 1, 80);
  const auto raw = path({{0.5, 1.5}, {2.5, 4.5}, {4.5, 1.5}});
  const auto candidate = path({{0.5, 1.5}, {2.5, 1.5}, {4.5, 1.5}});
  const auto deadline = Clock::now() + std::chrono::seconds(2);
  const auto baseline = measurePath(raw, grid, 1.0, false, deadline, {});
  const auto smoothed = measurePath(candidate, grid, 1.0, false, deadline, {});
  ASSERT_TRUE(baseline && smoothed);
  EXPECT_LT(smoothed->integrated, baseline->integrated);
  EXPECT_GT(smoothed->maximum, baseline->maximum);
  EXPECT_FALSE(acceptsSmoothing(raw, candidate, grid, 1.0, false, deadline, {}));
}

TEST(PathCost, RejectsHigherIntegratedCostAtSameMaximum)
{
  nav2_costmap_2d::Costmap2D grid(6, 6, 1.0, 0.0, 0.0, 0);
  grid.setCost(2, 0, 80);
  grid.setCost(2, 1, 80);
  const auto raw = path({{0.5, 0.5}, {2.5, 0.5}, {4.5, 0.5}});
  const auto candidate = path({{0.5, 0.5}, {2.5, 1.5}, {4.5, 0.5}});
  const auto deadline = Clock::now() + std::chrono::seconds(2);
  const auto baseline = measurePath(raw, grid, 1.0, false, deadline, {});
  const auto smoothed = measurePath(candidate, grid, 1.0, false, deadline, {});
  ASSERT_TRUE(baseline && smoothed);
  EXPECT_EQ(smoothed->maximum, baseline->maximum);
  EXPECT_GT(smoothed->integrated, baseline->integrated);
  EXPECT_FALSE(acceptsSmoothing(raw, candidate, grid, 1.0, false, deadline, {}));
}

TEST(PathCost, AcceptsFreeShorterPathAndRejectsBlockedCellBetweenPoses)
{
  nav2_costmap_2d::Costmap2D grid(6, 6, 1.0, 0.0, 0.0, 0);
  const auto raw = path({{0.5, 1.5}, {2.5, 4.5}, {4.5, 1.5}});
  const auto candidate = path({{0.5, 1.5}, {3.5, 1.5}, {4.5, 1.5}});
  const auto deadline = Clock::now() + std::chrono::seconds(2);
  EXPECT_TRUE(acceptsSmoothing(raw, candidate, grid, 1.0, false, deadline, {}));
  grid.setCost(2, 1, nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE);
  EXPECT_FALSE(acceptsSmoothing(raw, candidate, grid, 1.0, false, deadline, {}));
  grid.setCost(2, 1, nav2_costmap_2d::NO_INFORMATION);
  EXPECT_FALSE(measurePath(candidate, grid, 1.0, false, deadline, {}));
  EXPECT_TRUE(measurePath(candidate, grid, 1.0, true, deadline, {}));
}

TEST(PathCost, IntegratesDistanceInEachCellInBothDirections)
{
  nav2_costmap_2d::Costmap2D grid(3, 1, 1.0, 0.0, 0.0, 0);
  grid.setCost(1, 0, nav2_costmap_2d::MAX_NON_OBSTACLE);
  const auto deadline = Clock::now() + std::chrono::seconds(2);
  const auto forward = measurePath(
    path({{0.25, 0.5}, {2.75, 0.5}}), grid, 1.0, false, deadline, {});
  const auto reverse = measurePath(
    path({{2.75, 0.5}, {0.25, 0.5}}), grid, 1.0, false, deadline, {});
  ASSERT_TRUE(forward && reverse);
  EXPECT_DOUBLE_EQ(forward->integrated, 3.5);
  EXPECT_DOUBLE_EQ(reverse->integrated, forward->integrated);
}

TEST(PathCost, RefusesExpiredBudgetAndPropagatesCancellation)
{
  nav2_costmap_2d::Costmap2D grid(4, 4, 1.0, 0.0, 0.0, 0);
  const auto sample = path({{0.5, 0.5}, {3.5, 3.5}});
  EXPECT_FALSE(acceptsSmoothing(sample, sample, grid, 1.0, false, Clock::now(), {}));
  EXPECT_THROW(
    acceptsSmoothing(
      sample, sample, grid, 1.0, false, Clock::now() + std::chrono::seconds(2),
      [] {return true;}),
    nav2_core::PlannerCancelled);
}

}  // namespace

namespace {
using namespace aether_cost_aware_smac::retreat;
const Point start{0., 0., 0.};
const std::vector<Point> fp{{.275,.230,0.},{.275,-.250,0.},{-.320,-.250,0.},{-.320,.230,0.}};

TEST(RetreatWindow, RequiresKnownFrontGapAndMonotoneSeparation)
{
  nav2_costmap_2d::Costmap2D map(100, 100, .05, -2.5, -2.5, 0);
  map.setCost(56, 50, 255);
  EXPECT_FALSE(Window(map, start, fp).clear(start));
  map.setCost(56, 50, 254);
  Window window(map, start, fp);
  ASSERT_TRUE(window.engaged());
  double support = 0.;
  EXPECT_FALSE(window.advance(Point{-.001, 0., .04}, support));
  EXPECT_TRUE(window.advance(Point{-.02, 0., 0.}, support));
  EXPECT_FALSE(window.advance(Point{-.01, 0., 0.}, support));
  EXPECT_TRUE(window.advance(Point{-.18, 0., 0.}, support));
  map.setCost(41, 50, 254);
  EXPECT_FALSE(Window(map, start, fp).clear(Point{-.18, 0., 0.}));
}

TEST(RetreatWindow, RotatedCornerAndFrontContact)
{
  nav2_costmap_2d::Costmap2D map(100, 100, .05, -2.5, -2.5, 0);
  const Point diagonal{0.,0.,.7853981633974483};
  map.setCost(54, 54, 254);
  EXPECT_TRUE(Window(map, diagonal, fp).clear(diagonal));
  map.setCost(54, 53, 254);
  EXPECT_FALSE(Window(map, diagonal, fp).clear(diagonal));
  map.setCost(55, 50, 254);
  EXPECT_FALSE(Window(map, start, fp).clear(start));
}

TEST(RetreatWindow, ExteriorToggleDoesNotExemptRearOrSides)
{
  nav2_costmap_2d::Costmap2D map(100,100,.05,-2.5,-2.5,0);
  for (int value : {0,254,0,254}) {
    map.setCost(57,48,value);
    EXPECT_TRUE(Window(map, start, fp).clear(start));
  }
  for (int value : {254,255}) {
    for (auto ij : {std::pair{43,50},std::pair{50,54},std::pair{50,45},std::pair{55,50}}) {
      map.setCost(ij.first,ij.second,value);
      EXPECT_FALSE(Window(map, start, fp).clear(start));
      map.setCost(ij.first,ij.second,0);
    }
  }
}

TEST(RetreatWindow, AsymmetricEnvelopeIsRotatedAroundBaseLink)
{
  nav2_costmap_2d::Costmap2D map(500,500,.01,-2.5,-2.5,0);
  const Point turn{0.,0.,1.5707963267948966};
  map.setCost(279,250,254);
  EXPECT_TRUE(Window(map,start,fp).clear(start));
  map.setCost(220,250,254);
  EXPECT_FALSE(Window(map,start,fp).clear(start));
  EXPECT_TRUE(Window(map,turn,fp).clear(turn));
  map.setCost(250,220,254);
  EXPECT_FALSE(Window(map,turn,fp).clear(turn));
}

TEST(RetreatWindow, InteriorAndUnknownRemainBlocking)
{
  nav2_costmap_2d::Costmap2D map(100,100,.05,-2.5,-2.5,0);
  map.setCost(51,51,254);
  EXPECT_FALSE(Window(map,start,fp).clear(start));
  map.setCost(51,51,0);
  map.setCost(42,50,255);
  EXPECT_FALSE(Window(map,start,fp).clear(start));
  EXPECT_FALSE(Window(map,start,std::vector<Point>{}).clear(start));
}
}  // namespace
