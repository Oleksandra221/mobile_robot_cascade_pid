#ifndef CORE_KINEMATICS_MODELS_REVERSE_KINEMATICS_HPP
#define CORE_KINEMATICS_MODELS_REVERSE_KINEMATICS_HPP

#include "common/Types.hpp"
class IReverseKinematics
{
    public:
        IReverseKinematics() = default;

        void update(float pid_set_omega, float pid_set_speed)
        {
            m_target_left_wheel_speed = pid_set_speed - pid_set_omega * c_wheelbase / 2.0;
            m_target_right_wheel_speed = pid_set_speed + pid_set_omega * c_wheelbase / 2.0;
        }

        float getTargetLeftWheelSpeed()
        {
            return m_target_left_wheel_speed;
        }

        float getTargetRightWheelSpeed()
        {
            return m_target_right_wheel_speed;
        }
        private:
            float m_target_left_wheel_speed{};
            float m_target_right_wheel_speed{};
            const CommonTypes::Metr c_wheelbase{0.0};
};

#endif // CORE_KINEMATICS_MODELS_REVERSE_KINEMATICS_HPP