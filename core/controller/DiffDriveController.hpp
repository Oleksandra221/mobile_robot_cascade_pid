#include "controller/IPIDController.hpp"
#include "kinematics_models/IReverseKinematics.hpp"
#include "signals/IOdometry.hpp"
#include "common/Types.hpp"
#include <memory>


// To DO (Artem): add m_odometry logic
class DiffDriveController
{
    public:
        DiffDriveController(const CommonTypes::PID& regulator_params_left_wheel, const CommonTypes::PID& regulator_params_right_wheel)
        : m_pi_regulator_params_left_wheel(regulator_params_left_wheel)
        , m_pi_regulator_params_right_wheel(regulator_params_right_wheel)
        {
            m_pi_controller_left_wheel = std::make_unique<IPIDController>(m_pi_regulator_params_left_wheel);
            m_pi_controller_right_wheel = std::make_unique<IPIDController>(m_pi_regulator_params_right_wheel);
            m_reverse_kinematics = std::make_unique<IReverseKinematics>();
            m_odometry = std::make_unique<Odometry>(0.0,0.0,0.0); // wheelRadius,wheelBase, ticksPerRev
        };

        void init()
        {
            reset();
        }

        void update(
    int32_t left_encoder_ticks, int32_t right_encoder_ticks,
    float robot_speed_target, float robot_theta_target, float dt, CommonTypes::CTelemetry& out);
        void reset()
        {
            m_pi_controller_left_wheel->reset();
            m_pi_controller_right_wheel->reset();
            m_odometry->reset();
        }
    
        private:
            CommonTypes::PID m_pi_regulator_params_left_wheel;
            CommonTypes::PID m_pi_regulator_params_right_wheel;
            std::unique_ptr<IPIDController> m_pi_controller_left_wheel;
            std::unique_ptr<IPIDController> m_pi_controller_right_wheel;
            std::unique_ptr<IReverseKinematics> m_reverse_kinematics;
            std::unique_ptr<Odometry> m_odometry;
};
void DiffDriveController::update(
    int32_t left_encoder_ticks, int32_t right_encoder_ticks,
    float robot_speed_target, float robot_theta_target,
    float dt, CommonTypes::CTelemetry& out)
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
    // TO DO: {Artem} Forward Kinematics. The product of this step should give following output fields
    // current robot state
    out.v_L_odom = 0.0;
    out.v_R_odom = 0.0;
    out.x_odom = 0.0;
    out.y_odom = 0.0;
    out.theta_odom = 0.0;

    //currennt robot speed and theta
    // TO DO: {Artem }Pętla zewnętrzna – regulator PID - product should be robot's current theta and speed 

    /*input: robot's current theta and speed from Forward Kinematics + PID
    output: target wheels speed
    */
    m_reverse_kinematics->update(0.0, 0.0); 

    /*describtion: correction of current speed to achive target position 
    output: wheels encoder power supply
    */
    CommonTypes::Volt left_wheel_encoder_supply =  m_pi_controller_left_wheel->update(m_reverse_kinematics->getTargetLeftWheelSpeed(), out.v_L_odom, dt);
    CommonTypes::Volt right_wheel_encoder_supply = m_pi_controller_right_wheel->update(m_reverse_kinematics->getTargetRightWheelSpeed(), out.v_R_odom, dt);

    /*Bundles all intermediate values into one struct so Python can log them for your plots.*/
}