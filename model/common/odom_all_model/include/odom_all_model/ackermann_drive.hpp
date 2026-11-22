#pragma once

#include "odom_all_model/types.hpp"

namespace odom_all_model {

struct AckermannDriveParams {
    double wheel_radius{0.0};
    double wheel_base{0.0};
    double wheel_track{0.0};
    double max_steering_angle{0.0};
};

class AckermannDrive {
public:
    explicit AckermannDrive(AckermannDriveParams params);

    // Uses a least-squares estimate from both rear wheel speeds and both front
    // steering angles. Lateral body velocity is constrained to zero.
    [[nodiscard]] Twist2D forward(const AckermannState& state) const;

    // Returns rear wheel angular speeds and left/right front steering angles.
    [[nodiscard]] AckermannState inverse(const Twist2D& body_twist) const;

    [[nodiscard]] const AckermannDriveParams& params() const noexcept;

private:
    AckermannDriveParams params_;
};

}  // namespace odom_all_model
