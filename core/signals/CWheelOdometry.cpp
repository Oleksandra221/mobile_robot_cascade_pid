#include "headers/IWheelOdometry.hpp"
#include "common/headers/IMathHelper.hpp"
namespace Odometry
{

// float normalizeAngle(float angle) {
//         while (angle > static_cast<float>(M_PI))  angle -= 2.0f * static_cast<float>(M_PI);
//         while (angle < -static_cast<float>(M_PI)) angle += 2.0f * static_cast<float>(M_PI);
//         return angle;
// }

void IWheelOdometry::update(int32_t leftTicks, int32_t rightTicks, float dt) {
    if (dt <= 0.0f || m_robot_geometry.ticks_per_rev <= 0
        || m_robot_geometry.track_width_m <= 0.0f) {
        return;
    }

    const float dLeft = static_cast<float>(leftTicks) * m_metersPerTick;
    const float dRight = static_cast<float>(rightTicks) * m_metersPerTick;

    float rawVLeft  = dLeft / dt;
    float rawVRight = dRight / dt;

    m_state.left_wheel_speed  = m_filterAlpha * rawVLeft  + (1.0f - m_filterAlpha) * m_state.left_wheel_speed;
    m_state.right_wheel_speed = m_filterAlpha * rawVRight + (1.0f - m_filterAlpha) * m_state.right_wheel_speed;

    float dCenter = 0.5f * (dLeft + dRight);
    float dTheta  = (dRight - dLeft) / m_robot_geometry.track_width_m;

    m_state.x += dCenter * std::cos(m_state.theta);
    m_state.y += dCenter * std::sin(m_state.theta);
    m_state.theta = IMathHelper::wrapAngle(m_state.theta + dTheta);
}

void IWheelOdometry::reset(float x, float y, float theta) {
    m_state = {x, y, IMathHelper::wrapAngle(theta), 0.0f, 0.0f};
}
}