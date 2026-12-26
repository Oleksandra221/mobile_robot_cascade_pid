#include "headers/IWheelOdometry.hpp"

namespace Odometry
{
void IWheelOdometry::update(int32_t leftTicks, int32_t rightTicks, float dt) {
    if (dt <= 0.0f) {
        // return m_state;
        return;
    }

    // geometry not set yet (placeholder zeros) -> skip, otherwise we divide by zero
    if (m_robot_geometry.wheel_base <= 0.0f ||
        m_robot_geometry.left_encoder_ticks <= 0.0f ||
        m_robot_geometry.right_encoder_ticks <= 0.0f) {
        return;
    }

    // Prevent a huge velocity spike on the very first call
    if (m_isFirstUpdate) {
        m_prevLeftTicks = leftTicks;
        m_prevRightTicks = rightTicks;
        m_isFirstUpdate = false;
        // return m_state;
        return;
    }

    // 1. Delta ticks (handles 32-bit integer wrap-around naturally if using signed diff)
    int32_t dLeftTicks  = leftTicks - m_prevLeftTicks;
    int32_t dRightTicks = rightTicks - m_prevRightTicks;
    m_prevLeftTicks  = leftTicks;
    m_prevRightTicks = rightTicks;

    // 2. Distance traveled by each wheel [m]
    // one tick = 2*pi*r / N meters (N = ticks per wheel revolution)
    const float wheelCircumference = 2.0f * static_cast<float>(M_PI) * m_robot_geometry.wheel_radius;
    float dLeft  = static_cast<float>(dLeftTicks)  * wheelCircumference / m_robot_geometry.left_encoder_ticks;
    float dRight = static_cast<float>(dRightTicks) * wheelCircumference / m_robot_geometry.right_encoder_ticks;

    // 3. Raw wheel linear velocities [m/s]
    float rawVLeft  = dLeft / dt;
    float rawVRight = dRight / dt;

    // 4. Exponential Moving Average (Low-Pass Filter) to remove encoder quantization noise
    m_state.left_wheel_speed  = m_filterAlpha * rawVLeft  + (1.0f - m_filterAlpha) * m_state.left_wheel_speed;
    m_state.right_wheel_speed = m_filterAlpha * rawVRight + (1.0f - m_filterAlpha) * m_state.right_wheel_speed;

    // 5. Forward kinematics (Euler integration for pose)
    float dCenter = 0.5f * (dLeft + dRight);
    float dTheta  = (dRight - dLeft) / m_robot_geometry.wheel_base;

    m_state.x += dCenter * std::cos(m_state.theta);
    m_state.y += dCenter * std::sin(m_state.theta);
    m_state.theta = normalizeAngle(m_state.theta + dTheta);
}

void IWheelOdometry::reset(float x, float y, float theta) {
    m_isFirstUpdate = true;
    m_state = {x, y, normalizeAngle(theta), 0.0f, 0.0f};
}
}