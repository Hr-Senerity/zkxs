#include "odom_all_model/ackermann_drive.hpp"

#include <cmath>
#include <stdexcept>

#include "odom_all_model/angle.hpp"

namespace odom_all_model {
namespace {

constexpr double kVelocityEpsilon = 1e-9;

void validate_params(const AckermannDriveParams& params) {
    if (!std::isfinite(params.wheel_radius) || params.wheel_radius <= 0.0) {
        throw std::invalid_argument("wheel_radius must be finite and positive");
    }
    if (!std::isfinite(params.wheel_base) || params.wheel_base <= 0.0) {
        throw std::invalid_argument("wheel_base must be finite and positive");
    }
    if (!std::isfinite(params.wheel_track) || params.wheel_track <= 0.0) {
        throw std::invalid_argument("wheel_track must be finite and positive");
    }
    if (!std::isfinite(params.max_steering_angle) ||
        params.max_steering_angle <= 0.0 ||
        params.max_steering_angle >= kPi / 2.0) {
        throw std::invalid_argument(
            "max_steering_angle must be in the range (0, pi/2)");
    }
}

void validate_twist(const Twist2D& twist) {
    if (!std::isfinite(twist.vx) || !std::isfinite(twist.vy) ||
        !std::isfinite(twist.wz)) {
        throw std::invalid_argument("twist values must be finite");
    }
    if (std::abs(twist.vy) > kVelocityEpsilon) {
        throw std::domain_error(
            "an Ackermann drive cannot command lateral velocity");
    }
}

void validate_state(
    const AckermannState& state,
    double max_steering_angle) {
    if (!std::isfinite(state.rear_left_wheel_speed) ||
        !std::isfinite(state.rear_right_wheel_speed) ||
        !std::isfinite(state.front_left_steering_angle) ||
        !std::isfinite(state.front_right_steering_angle)) {
        throw std::invalid_argument("Ackermann state values must be finite");
    }
    if (std::abs(state.front_left_steering_angle) > max_steering_angle ||
        std::abs(state.front_right_steering_angle) > max_steering_angle) {
        throw std::domain_error("steering angle exceeds the configured limit");
    }
}

}  // namespace

AckermannDrive::AckermannDrive(AckermannDriveParams params)
    : params_(params) {
    validate_params(params_);
}

Twist2D AckermannDrive::forward(const AckermannState& state) const {
    validate_state(state, params_.max_steering_angle);

    // Solve a 2-variable least-squares system for vx and wz. The two rear
    // rows use measured wheel speeds. The front rows enforce zero lateral
    // velocity along each steered wheel's axle.
    double normal_00 = 0.0;
    double normal_01 = 0.0;
    double normal_11 = 0.0;
    double rhs_0 = 0.0;
    double rhs_1 = 0.0;

    const auto add_row = [&](double a, double b, double value) {
        normal_00 += a * a;
        normal_01 += a * b;
        normal_11 += b * b;
        rhs_0 += a * value;
        rhs_1 += b * value;
    };

    const double half_track = params_.wheel_track / 2.0;
    add_row(
        1.0,
        -half_track,
        params_.wheel_radius * state.rear_left_wheel_speed);
    add_row(
        1.0,
        half_track,
        params_.wheel_radius * state.rear_right_wheel_speed);

    const double sin_left = std::sin(state.front_left_steering_angle);
    const double cos_left = std::cos(state.front_left_steering_angle);
    add_row(
        -sin_left,
        sin_left * half_track + cos_left * params_.wheel_base,
        0.0);

    const double sin_right = std::sin(state.front_right_steering_angle);
    const double cos_right = std::cos(state.front_right_steering_angle);
    add_row(
        -sin_right,
        -sin_right * half_track + cos_right * params_.wheel_base,
        0.0);

    const double determinant = normal_00 * normal_11 -
                               normal_01 * normal_01;
    if (std::abs(determinant) < 1e-15) {
        throw std::domain_error("Ackermann state is numerically singular");
    }

    const double vx = (rhs_0 * normal_11 - normal_01 * rhs_1) /
                      determinant;
    const double wz = (normal_00 * rhs_1 - normal_01 * rhs_0) /
                      determinant;
    return {vx, 0.0, wz};
}

AckermannState AckermannDrive::inverse(const Twist2D& body_twist) const {
    validate_twist(body_twist);

    if (std::abs(body_twist.wz) < kVelocityEpsilon) {
        const double wheel_speed = body_twist.vx / params_.wheel_radius;
        return {wheel_speed, wheel_speed, 0.0, 0.0};
    }
    if (std::abs(body_twist.vx) < kVelocityEpsilon) {
        throw std::domain_error(
            "an Ackermann drive cannot rotate in place");
    }

    const double curvature = body_twist.wz / body_twist.vx;
    const double half_track = params_.wheel_track / 2.0;
    const double left_scale = 1.0 - curvature * half_track;
    const double right_scale = 1.0 + curvature * half_track;

    const double left_angle = std::atan2(
        params_.wheel_base * curvature,
        left_scale);
    const double right_angle = std::atan2(
        params_.wheel_base * curvature,
        right_scale);

    if (std::abs(left_angle) > params_.max_steering_angle ||
        std::abs(right_angle) > params_.max_steering_angle) {
        throw std::domain_error(
            "requested curvature exceeds the configured steering limit");
    }

    return {
        body_twist.vx * left_scale / params_.wheel_radius,
        body_twist.vx * right_scale / params_.wheel_radius,
        left_angle,
        right_angle,
    };
}

const AckermannDriveParams& AckermannDrive::params() const noexcept {
    return params_;
}

}  // namespace odom_all_model
