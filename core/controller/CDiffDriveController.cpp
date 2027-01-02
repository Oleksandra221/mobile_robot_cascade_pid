#include "headers/IDiffDriveController.hpp"
#include <cmath>
#include "common/headers/IMathHelper.hpp"

namespace Controller
{
void IDiffDriveController::update(
    int32_t left_encoder_ticks, int32_t right_encoder_ticks,
    float robot_speed_target, float robot_theta_target,
    float dt, CommonTypes::ControlOutput* out)
{
    if (out == nullptr || dt <= 0.0f) {
        return;
    }

    m_odometry->update(left_encoder_ticks, right_encoder_ticks, dt);
    const CommonTypes::RobotState state = m_odometry->getState();

    /*Wraps the difference between target and current heading, so the PID takes the shortest turn.*/
    const float heading_error = IMathHelper::wrapAngle(robot_theta_target - state.theta);
    
    const float omega_target = m_angular_pid_controller->update(
        state.theta + heading_error, state.theta, dt);

    m_reverse_kinematics->update(omega_target, robot_speed_target);

    out->u_left = m_pi_controller_left_wheel->update(
        m_reverse_kinematics->getTargetLeftWheelSpeed(), state.left_wheel_speed, dt);
    out->u_right = m_pi_controller_right_wheel->update(
        m_reverse_kinematics->getTargetRightWheelSpeed(), state.right_wheel_speed, dt);
    out->est_x = state.x;
    out->est_y = state.y;
    out->est_theta = state.theta;
    out->est_v_left = state.left_wheel_speed;
    out->est_v_right = state.right_wheel_speed;
}

void IDiffDriveController::init()
{
    reset();
}

void IDiffDriveController::reset()
{
    m_pi_controller_left_wheel->reset();
    m_pi_controller_right_wheel->reset();
    m_angular_pid_controller->reset();
    m_odometry->reset();
}
}