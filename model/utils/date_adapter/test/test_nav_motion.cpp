#include "date_adapter/nav_motion.hpp"

#include <cmath>

#include <gtest/gtest.h>

namespace date_adapter
{
namespace
{

TEST(NavMotion, ExpressesPointAtReferencePoseWithTranslationAndRotation)
{
  const double quarter_turn = std::acos(-1.0) / 2.0;
  const Pose first{1.0, Vec(10.0, 20.0, 3.0), Quat::Identity()};
  const Pose last{3.0, Vec(12.0, 20.0, 3.0),
    Quat(Eigen::AngleAxisd(quarter_turn, Vec::UnitZ()))};
  const auto reference = interpolate_pose(first, last, 2.0);
  EXPECT_TRUE(reference.p.isApprox(Vec(11.0, 20.0, 3.0)));
  EXPECT_TRUE(point_in_reference(Vec::UnitX(), first, reference).isZero(1e-12));
  EXPECT_TRUE(point_in_reference(Vec::UnitX(), reference, reference).isApprox(Vec::UnitX()));
  EXPECT_TRUE(point_in_reference(Vec::UnitX(), last, reference).isApprox(
      Vec(std::sqrt(2.0), 0.0, 0.0)));
}

TEST(NavMotion, UsesSamePoseWhenScanHasOneTimestamp)
{
  const Pose pose{1.0, Vec(12.0, 20.0, 3.0),
    Quat(Eigen::AngleAxisd(1.0, Vec::UnitZ()))};
  const auto reference = interpolate_pose(pose, pose, pose.t);
  EXPECT_TRUE(point_in_reference(Vec(2.0, 3.0, 4.0), pose, reference).isApprox(
      Vec(2.0, 3.0, 4.0)));
}

}  // namespace
}  // namespace date_adapter
