#pragma once

#include <array>

namespace odom_all_model {

// Position in the world frame. Units: m, m, rad.
struct Pose2D {
    double x{0.0};
    double y{0.0};
    double yaw{0.0};
};

// Velocity expressed in the robot body frame. Units: m/s, m/s, rad/s.
struct Twist2D {
    double vx{0.0};
    double vy{0.0};
    double wz{0.0};
};

struct DifferentialWheelSpeeds {
    double left{0.0};
    double right{0.0};
};

struct FourWheelDifferentialWheelSpeeds {
    double front_left{0.0};
    double front_right{0.0};
    double rear_left{0.0};
    double rear_right{0.0};
};

struct FourWheelDifferentialWheelRadii {
    double front_left{0.0};
    double front_right{0.0};
    double rear_left{0.0};
    double rear_right{0.0};
};

struct WheelCenterVelocity2D {
    double longitudinal{0.0};
    double lateral{0.0};
};

struct FourWheelDifferentialWheelCenterVelocities {
    WheelCenterVelocity2D front_left{};
    WheelCenterVelocity2D front_right{};
    WheelCenterVelocity2D rear_left{};
    WheelCenterVelocity2D rear_right{};
};

struct FourWheelDifferentialLinearValues {
    double front_left{0.0};
    double front_right{0.0};
    double rear_left{0.0};
    double rear_right{0.0};
};

struct AckermannState {
    double rear_left_wheel_speed{0.0};
    double rear_right_wheel_speed{0.0};
    double front_left_steering_angle{0.0};
    double front_right_steering_angle{0.0};
};

struct MecanumWheelSpeeds {
    double front_left{0.0};
    double front_right{0.0};
    double rear_left{0.0};
    double rear_right{0.0};
};

struct OmniThreeWheelSpeeds {
    std::array<double, 3> values{{0.0, 0.0, 0.0}};
};

}  // namespace odom_all_model
