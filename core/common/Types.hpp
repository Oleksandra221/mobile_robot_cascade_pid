#ifndef CORE_COMMON_TYPES_HPP
#define CORE_COMMON_TYPES_HPP

#include <cstdint>

namespace CommonTypes
{


typedef float Volt;
typedef float Metr;
typedef float Radians;

const Volt battery_voltage{12};


struct RobotState {
    Metr x;       // [m] estimated X position
    Metr y;       // [m] estimated Y position
    Radians theta;   // [rad] estimated heading in [-pi, pi]
    float left_wheel_speed;  // [m/s] filtered left wheel linear velocity
    float right_wheel_speed; // [m/s] filtered right wheel linear velocity
};

struct CTelemetry {
    // Odometry state 
    float x_odom;
    float y_odom;
    float theta_odom;
    float v_L_odom;
    float v_R_odom;

    // Intermediate targets
    float omega_target;
    float v_L_target;
    float v_R_target;

    // Final outputs 
    float pwm_L;
    float pwm_R;
};

struct RobotGeometry
{
    float wheel_radius;
    float wheel_base;
    float left_encoder_ticks; // ticks per revision
    float right_encoder_ticks; // ticks per revision
};
struct PID
{
    float K_p;
    float K_i;
    float K_d;
    float tau;
    Volt outMin;
    Volt outMax;

    PID(float K_p,
    float K_i, float K_d, float tau, float outMin,
    float outMax) 
    : K_p(K_p)
    , K_i(K_i)
    , K_d(K_d)
    , tau(tau)
    , outMin(outMin)
    , outMax(outMax) {}
};

struct RobotConfig {
    RobotGeometry geometry;     // Shared by WheelOdometry & ReverseKinematics
    PID linear_vel_pid;   // Inner loop (or left/right wheel PIDs)
    PID angular_vel_pid;  // Outer loop heading/angular PID
};

}
#endif // CORE_COMMON_TYPES_HPP