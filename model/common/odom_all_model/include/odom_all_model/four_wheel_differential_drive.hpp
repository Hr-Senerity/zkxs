#pragma once

#include "odom_all_model/types.hpp"

namespace odom_all_model {

struct FourWheelDifferentialDriveParams {
    FourWheelDifferentialWheelRadii wheel_radii{};
    double front_axle_offset{0.0};
    double rear_axle_offset{0.0};
    double wheel_track{0.0};
    double odometry_track{0.0};
};

struct FourWheelDifferentialInverseResult {
    FourWheelDifferentialWheelSpeeds wheel_speeds{};
    FourWheelDifferentialWheelCenterVelocities wheel_center_velocities{};
    FourWheelDifferentialLinearValues lateral_slip_velocities{};
};

struct FourWheelDifferentialForwardResult {
    Twist2D twist{};
    FourWheelDifferentialWheelCenterVelocities wheel_center_velocities{};
    FourWheelDifferentialLinearValues fit_residuals{};
    FourWheelDifferentialLinearValues longitudinal_slip_velocities{};
    FourWheelDifferentialLinearValues lateral_slip_velocities{};
    double left_synchronization_error{0.0};
    double right_synchronization_error{0.0};
    double rms_fit_residual{0.0};
    bool lateral_velocity_observable{false};
};

// Four fixed, independently driven wheels with explicit skid diagnostics.
class FourWheelDifferentialDrive {
public:
    explicit FourWheelDifferentialDrive(
        FourWheelDifferentialDriveParams params);

    [[nodiscard]] FourWheelDifferentialForwardResult forward(
        const FourWheelDifferentialWheelSpeeds& wheel_speeds,
        double assumed_lateral_velocity = 0.0) const;

    [[nodiscard]] FourWheelDifferentialInverseResult inverse(
        const Twist2D& body_twist) const;

    [[nodiscard]] FourWheelDifferentialWheelCenterVelocities
    wheel_center_velocities(const Twist2D& body_twist) const;

    [[nodiscard]] const FourWheelDifferentialDriveParams& params()
        const noexcept;

private:
    FourWheelDifferentialDriveParams params_;
};

}  // namespace odom_all_model
