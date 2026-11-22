#include "odom_all_model/omni_three_wheel.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace odom_all_model {
namespace {

using Matrix3 = std::array<std::array<double, 3>, 3>;

void validate_params(const OmniThreeWheelParams& params) {
    if (!std::isfinite(params.wheel_radius) || params.wheel_radius <= 0.0) {
        throw std::invalid_argument("wheel_radius must be finite and positive");
    }
    if (!std::isfinite(params.center_to_wheel) ||
        params.center_to_wheel <= 0.0) {
        throw std::invalid_argument(
            "center_to_wheel must be finite and positive");
    }
    for (const double angle : params.drive_direction_angles) {
        if (!std::isfinite(angle)) {
            throw std::invalid_argument(
                "drive direction angles must be finite");
        }
    }
}

Matrix3 invert(Matrix3 matrix) {
    std::array<std::array<double, 6>, 3> augmented{};
    for (std::size_t row = 0; row < 3; ++row) {
        for (std::size_t column = 0; column < 3; ++column) {
            augmented[row][column] = matrix[row][column];
            augmented[row][column + 3] = row == column ? 1.0 : 0.0;
        }
    }

    for (std::size_t pivot_column = 0; pivot_column < 3; ++pivot_column) {
        std::size_t pivot_row = pivot_column;
        for (std::size_t row = pivot_column + 1; row < 3; ++row) {
            if (std::abs(augmented[row][pivot_column]) >
                std::abs(augmented[pivot_row][pivot_column])) {
                pivot_row = row;
            }
        }
        if (std::abs(augmented[pivot_row][pivot_column]) < 1e-12) {
            throw std::domain_error(
                "omni-wheel geometry produces a singular Jacobian");
        }
        if (pivot_row != pivot_column) {
            std::swap(augmented[pivot_row], augmented[pivot_column]);
        }

        const double pivot = augmented[pivot_column][pivot_column];
        for (double& value : augmented[pivot_column]) {
            value /= pivot;
        }

        for (std::size_t row = 0; row < 3; ++row) {
            if (row == pivot_column) {
                continue;
            }
            const double factor = augmented[row][pivot_column];
            for (std::size_t column = 0; column < 6; ++column) {
                augmented[row][column] -=
                    factor * augmented[pivot_column][column];
            }
        }
    }

    Matrix3 result{};
    for (std::size_t row = 0; row < 3; ++row) {
        for (std::size_t column = 0; column < 3; ++column) {
            result[row][column] = augmented[row][column + 3];
        }
    }
    return result;
}

void validate_wheel_speeds(const OmniThreeWheelSpeeds& speeds) {
    for (const double speed : speeds.values) {
        if (!std::isfinite(speed)) {
            throw std::invalid_argument("wheel speeds must be finite");
        }
    }
}

void validate_twist(const Twist2D& twist) {
    if (!std::isfinite(twist.vx) || !std::isfinite(twist.vy) ||
        !std::isfinite(twist.wz)) {
        throw std::invalid_argument("twist values must be finite");
    }
}

}  // namespace

OmniThreeWheel::OmniThreeWheel(OmniThreeWheelParams params)
    : params_(params) {
    validate_params(params_);

    Matrix3 jacobian{};
    for (std::size_t row = 0; row < 3; ++row) {
        const double angle = params_.drive_direction_angles[row];
        jacobian[row] = {
            std::cos(angle),
            std::sin(angle),
            params_.center_to_wheel,
        };
    }
    inverse_jacobian_ = invert(jacobian);
}

Twist2D OmniThreeWheel::forward(
    const OmniThreeWheelSpeeds& wheel_speeds) const {
    validate_wheel_speeds(wheel_speeds);

    std::array<double, 3> twist_values{};
    for (std::size_t row = 0; row < 3; ++row) {
        for (std::size_t column = 0; column < 3; ++column) {
            twist_values[row] += inverse_jacobian_[row][column] *
                                 params_.wheel_radius *
                                 wheel_speeds.values[column];
        }
    }
    return {twist_values[0], twist_values[1], twist_values[2]};
}

OmniThreeWheelSpeeds OmniThreeWheel::inverse(
    const Twist2D& body_twist) const {
    validate_twist(body_twist);

    OmniThreeWheelSpeeds result;
    const std::array<double, 3> twist_values{{
        body_twist.vx,
        body_twist.vy,
        body_twist.wz,
    }};

    for (std::size_t wheel = 0; wheel < 3; ++wheel) {
        const double angle = params_.drive_direction_angles[wheel];
        result.values[wheel] =
            (std::cos(angle) * twist_values[0] +
             std::sin(angle) * twist_values[1] +
             params_.center_to_wheel * twist_values[2]) /
            params_.wheel_radius;
    }
    return result;
}

const OmniThreeWheelParams& OmniThreeWheel::params() const noexcept {
    return params_;
}

}  // namespace odom_all_model
