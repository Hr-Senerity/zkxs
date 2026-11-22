#include "odom_all_model/four_wheel_differential_drive.hpp"

#include <cmath>
#include <stdexcept>

namespace odom_all_model {
namespace {

bool is_finite(const FourWheelDifferentialWheelRadii& radii) {
    return std::isfinite(radii.front_left) &&
           std::isfinite(radii.front_right) &&
           std::isfinite(radii.rear_left) &&
           std::isfinite(radii.rear_right);
}

void validate_params(const FourWheelDifferentialDriveParams& params) {
    if (!is_finite(params.wheel_radii) ||
        params.wheel_radii.front_left <= 0.0 ||
        params.wheel_radii.front_right <= 0.0 ||
        params.wheel_radii.rear_left <= 0.0 ||
        params.wheel_radii.rear_right <= 0.0) {
        throw std::invalid_argument("all wheel radii must be finite and positive");
    }
    if (!std::isfinite(params.front_axle_offset) ||
        params.front_axle_offset < 0.0 ||
        !std::isfinite(params.rear_axle_offset) ||
        params.rear_axle_offset < 0.0 ||
        params.front_axle_offset + params.rear_axle_offset <= 0.0) {
        throw std::invalid_argument(
            "axle offsets must be finite and non-negative, with a positive sum");
    }
    if (!std::isfinite(params.wheel_track) || params.wheel_track <= 0.0) {
        throw std::invalid_argument("wheel_track must be finite and positive");
    }
    if (!std::isfinite(params.odometry_track) ||
        params.odometry_track <= 0.0) {
        throw std::invalid_argument("odometry_track must be finite and positive");
    }
}

void validate_wheel_speeds(
    const FourWheelDifferentialWheelSpeeds& speeds) {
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
    if (std::abs(twist.vy) > 1e-9) {
        throw std::domain_error(
            "a four-wheel differential drive cannot command lateral velocity");
    }
}

FourWheelDifferentialLinearValues wheel_linear_velocities(
    const FourWheelDifferentialWheelSpeeds& speeds,
    const FourWheelDifferentialWheelRadii& radii) {
    return {
        radii.front_left * speeds.front_left,
        radii.front_right * speeds.front_right,
        radii.rear_left * speeds.rear_left,
        radii.rear_right * speeds.rear_right,
    };
}

FourWheelDifferentialLinearValues lateral_values(
    const FourWheelDifferentialWheelCenterVelocities& velocities) {
    return {
        velocities.front_left.lateral,
        velocities.front_right.lateral,
        velocities.rear_left.lateral,
        velocities.rear_right.lateral,
    };
}

}  // namespace

FourWheelDifferentialDrive::FourWheelDifferentialDrive(
    FourWheelDifferentialDriveParams params)
    : params_(params) {
    validate_params(params_);
}

FourWheelDifferentialWheelCenterVelocities
FourWheelDifferentialDrive::wheel_center_velocities(
    const Twist2D& body_twist) const {
    if (!std::isfinite(body_twist.vx) || !std::isfinite(body_twist.vy) ||
        !std::isfinite(body_twist.wz)) {
        throw std::invalid_argument("twist values must be finite");
    }

    const double half_track = params_.wheel_track / 2.0;
    const double left_longitudinal =
        body_twist.vx - half_track * body_twist.wz;
    const double right_longitudinal =
        body_twist.vx + half_track * body_twist.wz;
    const double front_lateral =
        body_twist.vy + params_.front_axle_offset * body_twist.wz;
    const double rear_lateral =
        body_twist.vy - params_.rear_axle_offset * body_twist.wz;

    return {
        {left_longitudinal, front_lateral},
        {right_longitudinal, front_lateral},
        {left_longitudinal, rear_lateral},
        {right_longitudinal, rear_lateral},
    };
}

FourWheelDifferentialForwardResult FourWheelDifferentialDrive::forward(
    const FourWheelDifferentialWheelSpeeds& wheel_speeds,
    double assumed_lateral_velocity) const {
    validate_wheel_speeds(wheel_speeds);
    if (!std::isfinite(assumed_lateral_velocity)) {
        throw std::invalid_argument(
            "assumed_lateral_velocity must be finite");
    }

    const auto measured =
        wheel_linear_velocities(wheel_speeds, params_.wheel_radii);
    const double left_mean =
        (measured.front_left + measured.rear_left) / 2.0;
    const double right_mean =
        (measured.front_right + measured.rear_right) / 2.0;

    const Twist2D twist{
        (left_mean + right_mean) / 2.0,
        assumed_lateral_velocity,
        (right_mean - left_mean) / params_.odometry_track,
    };
    const auto centers = wheel_center_velocities(twist);

    const double fitted_left =
        twist.vx - params_.odometry_track * twist.wz / 2.0;
    const double fitted_right =
        twist.vx + params_.odometry_track * twist.wz / 2.0;
    const FourWheelDifferentialLinearValues fit_residuals{
        measured.front_left - fitted_left,
        measured.front_right - fitted_right,
        measured.rear_left - fitted_left,
        measured.rear_right - fitted_right,
    };
    const FourWheelDifferentialLinearValues longitudinal_slips{
        measured.front_left - centers.front_left.longitudinal,
        measured.front_right - centers.front_right.longitudinal,
        measured.rear_left - centers.rear_left.longitudinal,
        measured.rear_right - centers.rear_right.longitudinal,
    };
    const double squared_residual_sum =
        fit_residuals.front_left * fit_residuals.front_left +
        fit_residuals.front_right * fit_residuals.front_right +
        fit_residuals.rear_left * fit_residuals.rear_left +
        fit_residuals.rear_right * fit_residuals.rear_right;

    return {
        twist,
        centers,
        fit_residuals,
        longitudinal_slips,
        lateral_values(centers),
        measured.front_left - measured.rear_left,
        measured.front_right - measured.rear_right,
        std::sqrt(squared_residual_sum / 4.0),
        false,
    };
}

FourWheelDifferentialInverseResult FourWheelDifferentialDrive::inverse(
    const Twist2D& body_twist) const {
    validate_twist(body_twist);

    const auto centers = wheel_center_velocities(body_twist);
    const FourWheelDifferentialWheelSpeeds speeds{
        centers.front_left.longitudinal /
            params_.wheel_radii.front_left,
        centers.front_right.longitudinal /
            params_.wheel_radii.front_right,
        centers.rear_left.longitudinal /
            params_.wheel_radii.rear_left,
        centers.rear_right.longitudinal /
            params_.wheel_radii.rear_right,
    };

    return {
        speeds,
        centers,
        lateral_values(centers),
    };
}

const FourWheelDifferentialDriveParams&
FourWheelDifferentialDrive::params() const noexcept {
    return params_;
}

}  // namespace odom_all_model
