#include "headers/IDiffDriveController.hpp"

namespace Controller
{
void IDiffDriveController::update(
    int32_t left_encoder_ticks, int32_t right_encoder_ticks,
    float robot_speed_target, float robot_theta_target,
    float dt, CommonTypes::CTelemetry* out)
{
    //calculation od v_l_odometry, v_r_odometry
    /*
        Forward Kinematics

        • Fields: x_odom, y_odom, theta_odom, v_L_odom, v_R_odom
        • How it's calculated: Takes the raw encoder ticks (leftTicks, rightTicks), 
        computes individual wheel velocities (v_L_odom, v_R_odom), 
        and integrates them using forward kinematics to estimate the robot's 2D pose 
        (x_odom, y_odom, theta_odom).
    */
    // Odometry: encoder ticks -> wheel speeds and robot pose (x, y, theta)
    m_odometry->update(left_encoder_ticks, right_encoder_ticks, dt);
    const CommonTypes::RobotState state = m_odometry->getState();

    out->v_L_odom   = state.left_wheel_speed;
    out->v_R_odom   = state.right_wheel_speed;
    out->x_odom     = state.x;
    out->y_odom     = state.y;
    out->theta_odom = state.theta;

    //currennt robot speed and theta
    // TO DO: {Artem }Pętla zewnętrzna – regulator PID - product should be robot's current theta and speed 

    /*input: robot's current theta and speed from Forward Kinematics + PID
    output: target wheels speed
    */
    m_reverse_kinematics->update(0.0, 0.0); 

    /*describtion: correction of current speed to achive target position 
    output: wheels encoder power supply
    */
    CommonTypes::Volt left_wheel_encoder_supply =  m_pi_controller_left_wheel->update(m_reverse_kinematics->getTargetLeftWheelSpeed(), out->v_L_odom, dt);
    CommonTypes::Volt right_wheel_encoder_supply = m_pi_controller_right_wheel->update(m_reverse_kinematics->getTargetRightWheelSpeed(), out->v_R_odom, dt);

    /*Bundles all intermediate values into one struct so Python can log them for your plots.*/
}

void IDiffDriveController::reset()
{
    m_odometry->reset();
}
}