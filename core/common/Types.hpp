#pragma once
#ifndef CORE_COMMON_TYPES_HPP
#define CORE_COMMON_TYPES_HPP

#include <cstdint>
// #include <cmath>
namespace CommonTypes
{

// float wrapAngle(float angle) {
//     // Assumes radians [-pi, pi]. If working in degrees, replace M_PI with 180.0f
//     constexpr float PI = 3.14159265358979323846f;
//     constexpr float TWO_PI = 2.0f * PI;
//     angle = std::fmod(angle + PI, TWO_PI);
//     if (angle < 0.0f) {
//         angle += TWO_PI;
//     }
//     return angle - PI;
// }

typedef float Volt;
typedef float Metr;
typedef float Radians;

const Volt battery_voltage{12};

extern "C" {

struct RobotGeometry {
    float wheel_radius_m;
    float track_width_m;
    int32_t ticks_per_rev;
};

struct PID {
    float K_p;
    float K_i;
    float K_d;
    float tau;
    float outMin;
    float outMax;
    float P_b{0.4f}; // for smoothing reaction to jumps by P regulator 
};

struct RobotConfig {
     RobotGeometry geometry;     // Shared by WheelOdometry & ReverseKinematics
    PID linear_vel_pid;   // Inner loop (or left/right wheel PIDs)
    PID angular_vel_pid;  // Outer loop heading/angular PID
};

struct ControlOutput { // instead CTelemetry
    float u_left;
    float u_right;
    float est_x;
    float est_y;
    float est_theta;
    float est_v_left;
    float est_v_right;
};

struct RobotState {
    Metr x;
    Metr y;
    Radians theta;
    float left_wheel_speed;
    float right_wheel_speed;
};

} // extern "C"

}
#endif // CORE_COMMON_TYPES_HPP