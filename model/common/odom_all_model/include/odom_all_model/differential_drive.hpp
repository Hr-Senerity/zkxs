#pragma once

#include "odom_all_model/types.hpp"

namespace odom_all_model {

struct DifferentialDriveParams {
    double wheel_radius{0.0};
    double wheel_track{0.0};
};

class DifferentialDrive {
public:
    explicit DifferentialDrive(DifferentialDriveParams params);

    [[nodiscard]] Twist2D forward(
        const DifferentialWheelSpeeds& wheel_speeds) const;

    [[nodiscard]] DifferentialWheelSpeeds inverse(
        const Twist2D& body_twist) const;

    [[nodiscard]] const DifferentialDriveParams& params() const noexcept;

private:
    DifferentialDriveParams params_;
};

}  // namespace odom_all_model
