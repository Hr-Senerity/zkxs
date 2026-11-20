#include <chrono>
#include <initializer_list>
#include <utility>

#include <gtest/gtest.h>

#include "zkxs_cost_aware_smac/path_cost.hpp"

namespace
{

using zkxs_cost_aware_smac::acceptsSmoothing;
using zkxs_cost_aware_smac::Clock;
using zkxs_cost_aware_smac::measurePath;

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
