#ifndef CORE_CONTROLLER_HEADERS_I_DIFF_DRIVE_CONTROLLER_HPP
#define CORE_CONTROLLER_HEADERS_I_DIFF_DRIVE_CONTROLLER_HPP

#include "IPIDController.hpp"
#include "kinematics_models/headers/IReverseKinematics.hpp"
#include "signals/headers/IWheelOdometry.hpp"
#include "common/Types.hpp"
#include <memory>
namespace Controller
{

// To DO (Artem): add m_odometry logic
class IDiffDriveController
{
    public:

        using IReverseKinematics = KinematicModels::IReverseKinematics;
        using IWheelOdometry = Odometry::IWheelOdometry;

        IDiffDriveController(const CommonTypes::PID& regulator_params_left_wheel, const CommonTypes::PID& regulator_params_right_wheel)
        : m_pi_regulator_params_left_wheel(regulator_params_left_wheel)
        , m_pi_regulator_params_right_wheel(regulator_params_right_wheel)
        {
            m_pi_controller_left_wheel = std::make_unique<IPIDController>(m_pi_regulator_params_left_wheel);
            m_pi_controller_right_wheel = std::make_unique<IPIDController>(m_pi_regulator_params_right_wheel);
            m_reverse_kinematics = std::make_unique<IReverseKinematics>();
            // geometry is a placeholder until we choose the robot; alpha = 1.0 -> no low-pass filter, like in the project card
            m_odometry = std::make_unique<IWheelOdometry>(CommonTypes::RobotGeometry{}, 1.0f);
        };

        void init();
        void reset();
        void update(
    int32_t left_encoder_ticks, int32_t right_encoder_ticks,
    float robot_speed_target, float robot_theta_target, float dt, CommonTypes::CTelemetry*  out);
    
        private:
            CommonTypes::PID m_pi_regulator_params_left_wheel;
            CommonTypes::PID m_pi_regulator_params_right_wheel;
            std::unique_ptr<IPIDController> m_pi_controller_left_wheel;
            std::unique_ptr<IPIDController> m_pi_controller_right_wheel;
            std::unique_ptr<IReverseKinematics> m_reverse_kinematics;
            std::unique_ptr<Odometry::IWheelOdometry> m_odometry;
};
}

#endif // CORE_CONTROLLER_HEADERS_I_DIFF_DRIVE_CONTROLLER_HPP