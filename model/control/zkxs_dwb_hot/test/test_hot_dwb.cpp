#include "zkxs_dwb_hot/hot_dwb.hpp"
#include "zkxs_dwb_hot/translation_first.hpp"

#include <limits>
#include <memory>
#include <vector>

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

class PlannerFixture : public zkxs_dwb_hot::HotDwbLocalPlanner
{
public:
  void start(const nav2_util::LifecycleNode::SharedPtr & node)
  {
    auto a = std::make_shared<ConstantCritic>(2.0);
    auto b = std::make_shared<ConstantCritic>(3.0);
    a->initialize(node, "A", "FollowPath", nullptr);
    b->initialize(node, "B", "FollowPath", nullptr);
    critics_ = {a, b};
    short_circuit_trajectory_evaluation_ = false;
    trackCriticScales(node, "FollowPath");
  }

  void nextCycle() {applyCriticScales();}
};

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
    zkxs_dwb_hot::TranslationFirstTrajectoryGenerator ordered;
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

}  // namespace
