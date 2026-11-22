#pragma once

#include <array>

#include "odom_all_model/angle.hpp"
#include "odom_all_model/types.hpp"

namespace odom_all_model {

struct OmniThreeWheelParams {
    double wheel_radius{0.0};
    double center_to_wheel{0.0};
    // Each wheel is assumed to be positioned at angle - pi/2 from its drive
    // direction, so the positive drive direction is CCW-tangential.
    std::array<double, 3> drive_direction_angles{{
        kPi / 2.0,
        7.0 * kPi / 6.0,
        11.0 * kPi / 6.0,
    }};
};

class OmniThreeWheel {
public:
    explicit OmniThreeWheel(OmniThreeWheelParams params);

    [[nodiscard]] Twist2D forward(
        const OmniThreeWheelSpeeds& wheel_speeds) const;

    [[nodiscard]] OmniThreeWheelSpeeds inverse(
        const Twist2D& body_twist) const;

    [[nodiscard]] const OmniThreeWheelParams& params() const noexcept;

private:
    OmniThreeWheelParams params_;
    std::array<std::array<double, 3>, 3> inverse_jacobian_{};
};

}  // namespace odom_all_model
