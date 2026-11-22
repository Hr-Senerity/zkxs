#include "odom_all_model/differential_drive.hpp"

#include <cmath>
#include <stdexcept>

namespace odom_all_model {
namespace {

void validate_params(const DifferentialDriveParams& params) {
    if (!std::isfinite(params.wheel_radius) || params.wheel_radius <= 0.0) {
        throw std::invalid_argument("wheel_radius must be finite and positive");
    }
    if (!std::isfinite(params.wheel_track) || params.wheel_track <= 0.0) {
        throw std::invalid_argument("wheel_track must be finite and positive");
    }
}

void validate_wheel_speeds(const DifferentialWheelSpeeds& speeds) {
    if (!std::isfinite(speeds.left) || !std::isfinite(speeds.right)) {
        throw std::invalid_argument("wheel speeds must be finite");
    }
}

void validate_twist(const Twist2D& twist) {
    if (!std::isfinite(twist.vx) || !std::isfinite(twist.vy) ||
        !std::isfinite(twist.wz)) {
        throw std::invalid_argument("twist values must be finite");
    }
    if (std::abs(twist.vy) > 1e-9) {
        throw std::domain_error(
            "a differential drive cannot command lateral velocity");
    }
}

}  // namespace

DifferentialDrive::DifferentialDrive(DifferentialDriveParams params)
    : params_(params) {
    validate_params(params_);
}

Twist2D DifferentialDrive::forward(
    const DifferentialWheelSpeeds& wheel_speeds) const {
    validate_wheel_speeds(wheel_speeds);

    const double left_velocity = params_.wheel_radius * wheel_speeds.left;
    const double right_velocity = params_.wheel_radius * wheel_speeds.right;

    return {
        (left_velocity + right_velocity) / 2.0,
        0.0,
        (right_velocity - left_velocity) / params_.wheel_track,
    };
}

DifferentialWheelSpeeds DifferentialDrive::inverse(
    const Twist2D& body_twist) const {
    validate_twist(body_twist);

    const double half_track = params_.wheel_track / 2.0;
    return {
        (body_twist.vx - half_track * body_twist.wz) /
            params_.wheel_radius,
        (body_twist.vx + half_track * body_twist.wz) /
            params_.wheel_radius,
    };
}

const DifferentialDriveParams& DifferentialDrive::params() const noexcept {
    return params_;
}

}  // namespace odom_all_model
