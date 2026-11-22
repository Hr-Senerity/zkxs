#include "odom_all_model/odometry.hpp"

#include <cmath>
#include <stdexcept>

#include "odom_all_model/angle.hpp"

namespace odom_all_model {
namespace {

bool is_finite(const Pose2D& pose) {
    return std::isfinite(pose.x) && std::isfinite(pose.y) &&
           std::isfinite(pose.yaw);
}

bool is_finite(const Twist2D& twist) {
    return std::isfinite(twist.vx) && std::isfinite(twist.vy) &&
           std::isfinite(twist.wz);
}

}  // namespace

Pose2D integrate_odometry(
    const Pose2D& pose,
    const Twist2D& body_twist,
    double dt_seconds,
    double angular_epsilon) {
    if (!is_finite(pose)) {
        throw std::invalid_argument("pose values must be finite");
    }
    if (!is_finite(body_twist)) {
        throw std::invalid_argument("twist values must be finite");
    }
    if (!std::isfinite(dt_seconds) || dt_seconds < 0.0) {
        throw std::invalid_argument("dt_seconds must be finite and non-negative");
    }
    if (!std::isfinite(angular_epsilon) || angular_epsilon <= 0.0) {
        throw std::invalid_argument("angular_epsilon must be finite and positive");
    }
    if (dt_seconds == 0.0) {
        return pose;
    }

    const double delta_yaw = body_twist.wz * dt_seconds;
    double body_dx = 0.0;
    double body_dy = 0.0;

    if (std::abs(body_twist.wz) < angular_epsilon) {
        body_dx = body_twist.vx * dt_seconds;
        body_dy = body_twist.vy * dt_seconds;
    } else {
        const double sin_delta = std::sin(delta_yaw);
        const double one_minus_cos_delta = 1.0 - std::cos(delta_yaw);
        body_dx = (body_twist.vx * sin_delta -
                   body_twist.vy * one_minus_cos_delta) /
                  body_twist.wz;
        body_dy = (body_twist.vx * one_minus_cos_delta +
                   body_twist.vy * sin_delta) /
                  body_twist.wz;
    }

    const double cos_yaw = std::cos(pose.yaw);
    const double sin_yaw = std::sin(pose.yaw);

    Pose2D result;
    result.x = pose.x + cos_yaw * body_dx - sin_yaw * body_dy;
    result.y = pose.y + sin_yaw * body_dx + cos_yaw * body_dy;
    result.yaw = normalize_angle(pose.yaw + delta_yaw);
    return result;
}

}  // namespace odom_all_model
