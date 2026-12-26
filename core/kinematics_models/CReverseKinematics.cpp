#include "headers/IReverseKinematics.hpp"

namespace KinematicModels {
void IReverseKinematics::update(float pid_set_omega, float pid_set_speed)
{
    m_target_left_wheel_speed = pid_set_speed - pid_set_omega * c_wheelbase / 2.0;
    m_target_right_wheel_speed = pid_set_speed + pid_set_omega * c_wheelbase / 2.0;
}

float IReverseKinematics::getTargetLeftWheelSpeed()
{
    return m_target_left_wheel_speed;
}

float IReverseKinematics::getTargetRightWheelSpeed()
{
    return m_target_right_wheel_speed;
}

}