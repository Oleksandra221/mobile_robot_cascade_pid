#ifndef CORE_CONTROLLER_HEADERS_I_DIFF_DRIVE_CONTROLLER_HPP
#define CORE_CONTROLLER_HEADERS_I_DIFF_DRIVE_CONTROLLER_HPP

#include "IPIDController.hpp"
#include "kinematics_models/headers/IReverseKinematics.hpp"
#include "signals/headers/IWheelOdometry.hpp"
#include "common/Types.hpp"
#include <memory>
namespace Controller
{

class IDiffDriveController
{
    public:

        using IReverseKinematics = KinematicModels::IReverseKinematics;
        using IWheelOdometry = Odometry::IWheelOdometry;

        explicit IDiffDriveController(const CommonTypes::RobotConfig& config)
        : m_pi_regulator_params_left_wheel(config.linear_vel_pid)
        , m_pi_regulator_params_right_wheel(config.linear_vel_pid)
        , m_angular_vel_pid_params(config.angular_vel_pid)
        {
            m_pi_controller_left_wheel = std::make_unique<IPIDController>(m_pi_regulator_params_left_wheel);
            m_pi_controller_right_wheel = std::make_unique<IPIDController>(m_pi_regulator_params_right_wheel);
            m_angular_pid_controller = std::make_unique<IPIDController>(m_angular_vel_pid_params, true);
            m_reverse_kinematics = std::make_unique<IReverseKinematics>(config.geometry.track_width_m);
            m_odometry = std::make_unique<IWheelOdometry>(config.geometry);
        };

        void init();
        void reset();
        void update(
    int32_t left_encoder_ticks, int32_t right_encoder_ticks,
    float robot_speed_target, float robot_theta_target, float dt, CommonTypes::ControlOutput* out);
    
        private:
            CommonTypes::PID m_pi_regulator_params_left_wheel;
            CommonTypes::PID m_pi_regulator_params_right_wheel;
            CommonTypes::PID m_angular_vel_pid_params;
            std::unique_ptr<IPIDController> m_pi_controller_left_wheel;
            std::unique_ptr<IPIDController> m_pi_controller_right_wheel;
            std::unique_ptr<IPIDController> m_angular_pid_controller;
            std::unique_ptr<IReverseKinematics> m_reverse_kinematics;
            std::unique_ptr<Odometry::IWheelOdometry> m_odometry;
};
}

#endif // CORE_CONTROLLER_HEADERS_I_DIFF_DRIVE_CONTROLLER_HPP