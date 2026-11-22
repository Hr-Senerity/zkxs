#pragma once

#include "odom_all_model/types.hpp"

namespace odom_all_model {

// Layout is named from the top projection of the four ground-contact
// roller axes. O is the common, non-concurrent arrangement.
enum class MecanumRollerLayout {
    kX,
    kO,
};

struct MecanumDriveParams {
    double wheel_radius{0.0};
    double half_wheel_base{0.0};
    double half_wheel_track{0.0};
    MecanumRollerLayout roller_layout{MecanumRollerLayout::kO};
};

// Four-wheel mecanum model using FL/FR/RL/RR wheel order.
class MecanumDrive {
public:
    explicit MecanumDrive(MecanumDriveParams params);

    [[nodiscard]] Twist2D forward(
        const MecanumWheelSpeeds& wheel_speeds) const;

    [[nodiscard]] MecanumWheelSpeeds inverse(
        const Twist2D& body_twist) const;

    [[nodiscard]] const MecanumDriveParams& params() const noexcept;

private:
    MecanumDriveParams params_;
};

}  // namespace odom_all_model
