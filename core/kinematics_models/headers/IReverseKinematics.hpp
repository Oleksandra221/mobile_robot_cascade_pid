#ifndef CORE_KINEMATICS_MODELS_REVERSE_KINEMATICS_HPP
#define CORE_KINEMATICS_MODELS_REVERSE_KINEMATICS_HPP

#include "common/Types.hpp"

namespace KinematicModels
{
    
class IReverseKinematics
{
    public:
        explicit IReverseKinematics(float track_width_m)
            : c_wheelbase(track_width_m) {}

        void update(float pid_set_omega, float pid_set_speed);

        float getTargetLeftWheelSpeed();

        float getTargetRightWheelSpeed();
        private:
            float m_target_left_wheel_speed{};
            float m_target_right_wheel_speed{};
            const CommonTypes::Metr c_wheelbase;
};

}
#endif // CORE_KINEMATICS_MODELS_REVERSE_KINEMATICS_HPP