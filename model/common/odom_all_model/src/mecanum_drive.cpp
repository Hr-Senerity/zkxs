#include "odom_all_model/mecanum_drive.hpp"

#include <cmath>
#include <stdexcept>

namespace odom_all_model {
namespace {

double layout_sign(MecanumRollerLayout layout) {
    switch (layout) {
        case MecanumRollerLayout::kO:
            return 1.0;
        case MecanumRollerLayout::kX:
            return -1.0;
    }
    throw std::invalid_argument("unknown mecanum roller layout");
}

void validate_params(const MecanumDriveParams& params) {
    if (!std::isfinite(params.wheel_radius) || params.wheel_radius <= 0.0) {
        throw std::invalid_argument("wheel_radius must be finite and positive");
    }
    if (!std::isfinite(params.half_wheel_base) ||
        params.half_wheel_base <= 0.0) {
        throw std::invalid_argument(
            "half_wheel_base must be finite and positive");
    }
    if (!std::isfinite(params.half_wheel_track) ||
        params.half_wheel_track <= 0.0) {
        throw std::invalid_argument(
            "half_wheel_track must be finite and positive");
    }

    const double sign = layout_sign(params.roller_layout);
    const double rotation_arm =
        params.half_wheel_base + sign * params.half_wheel_track;
    if (std::abs(rotation_arm) < 1e-12) {
        throw std::domain_error(
            "X-layout mecanum geometry is singular when half wheel base "
            "equals half wheel track");
    }
}

void validate_wheel_speeds(const MecanumWheelSpeeds& speeds) {
    if (!std::isfinite(speeds.front_left) ||
        !std::isfinite(speeds.front_right) ||
        !std::isfinite(speeds.rear_left) ||
        !std::isfinite(speeds.rear_right)) {
        throw std::invalid_argument("wheel speeds must be finite");
    }
}

void validate_twist(const Twist2D& twist) {
    if (!std::isfinite(twist.vx) || !std::isfinite(twist.vy) ||
        !std::isfinite(twist.wz)) {
        throw std::invalid_argument("twist values must be finite");
    }
}

}  // namespace

MecanumDrive::MecanumDrive(MecanumDriveParams params) : params_(params) {
    validate_params(params_);
}

Twist2D MecanumDrive::forward(
    const MecanumWheelSpeeds& wheel_speeds) const {
    validate_wheel_speeds(wheel_speeds);

    const double scale = params_.wheel_radius / 4.0;
    const double sign = layout_sign(params_.roller_layout);
    const double rotation_arm =
        params_.half_wheel_base +
        sign * params_.half_wheel_track;

    return {
        scale * (wheel_speeds.front_left + wheel_speeds.front_right +
                 wheel_speeds.rear_left + wheel_speeds.rear_right),
        scale * sign *
            (-wheel_speeds.front_left + wheel_speeds.front_right +
             wheel_speeds.rear_left - wheel_speeds.rear_right),
        scale * (-wheel_speeds.front_left + wheel_speeds.front_right -
                 wheel_speeds.rear_left + wheel_speeds.rear_right) /
            rotation_arm,
    };
}

MecanumWheelSpeeds MecanumDrive::inverse(
    const Twist2D& body_twist) const {
    validate_twist(body_twist);

    const double sign = layout_sign(params_.roller_layout);
    const double rotation_arm =
        params_.half_wheel_base +
        sign * params_.half_wheel_track;
    const double rotation_velocity = rotation_arm * body_twist.wz;
    const double inverse_radius = 1.0 / params_.wheel_radius;

    return {
        inverse_radius *
            (body_twist.vx - sign * body_twist.vy -
             rotation_velocity),
        inverse_radius *
            (body_twist.vx + sign * body_twist.vy +
             rotation_velocity),
        inverse_radius *
            (body_twist.vx + sign * body_twist.vy -
             rotation_velocity),
        inverse_radius *
            (body_twist.vx - sign * body_twist.vy +
             rotation_velocity),
    };
}

const MecanumDriveParams& MecanumDrive::params() const noexcept {
    return params_;
}

}  // namespace odom_all_model
