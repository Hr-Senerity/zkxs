#pragma once

#include <cmath>
#include <stdexcept>

namespace odom_all_model {

inline constexpr double kPi = 3.141592653589793238462643383279502884;

// Normalizes an angle to [-pi, pi).
inline double normalize_angle(double angle_rad) {
    if (!std::isfinite(angle_rad)) {
        throw std::invalid_argument("angle must be finite");
    }

    const double two_pi = 2.0 * kPi;
    double normalized = std::fmod(angle_rad + kPi, two_pi);
    if (normalized < 0.0) {
        normalized += two_pi;
    }
    return normalized - kPi;
}

}  // namespace odom_all_model
