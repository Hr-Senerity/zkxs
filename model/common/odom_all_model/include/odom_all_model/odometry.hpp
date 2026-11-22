#pragma once

#include "odom_all_model/types.hpp"

namespace odom_all_model {

// Integrates a constant body-frame twist over dt seconds using the exact SE(2)
// solution. The returned pose is expressed in the same world frame as pose.
Pose2D integrate_odometry(
    const Pose2D& pose,
    const Twist2D& body_twist,
    double dt_seconds,
    double angular_epsilon = 1e-9);

}  // namespace odom_all_model
