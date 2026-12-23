#pragma once
#include <cstdint>
#include <cmath>
#include "common/Types.hpp"
class Odometry {

private:
    // Physical parameters
    float m_wheel_radius;    // R [m]
    float m_wheelBase;      // L [m] distance between wheels
    float m_metersPerTick;  // Precomputed (2 * pi * R) / PPR
    float m_filterAlpha;    // Low-pass filter coefficient in [0, 1]

    // State variables
    bool m_isFirstUpdate;
    int32_t m_prevLeftTicks;
    int32_t m_prevRightTicks;
    CommonTypes::RobotState m_state;

    static float normalizeAngle(float angle) {
        while (angle > static_cast<float>(M_PI))  angle -= 2.0f * static_cast<float>(M_PI);
        while (angle < -static_cast<float>(M_PI)) angle += 2.0f * static_cast<float>(M_PI);
        return angle;
    }

public:
    /**
     * @param wheelRadius   Wheel radius R [m]
     * @param wheelBase     Distance between left and right wheels L [m]
     * @param ticksPerRev   Encoder pulses per full wheel revolution (PPR)
     * @param filterAlpha   Smoothing factor (0.0 = no update, 1.0 = no filter; 0.2-0.4 is typical)
     */
    Odometry(float wheelRadius, float wheelBase, int32_t ticksPerRev, float filterAlpha = 0.3f)
        : m_wheel_radius(wheelRadius),
          m_wheelBase(wheelBase),
          m_metersPerTick((2.0f * static_cast<float>(M_PI) * wheelRadius) / static_cast<float>(ticksPerRev)),
          m_filterAlpha(filterAlpha),
          m_isFirstUpdate(true),
          m_prevLeftTicks(0),
          m_prevRightTicks(0),
          m_state{0.0f, 0.0f, 0.0f, 0.0f, 0.0f} {}

    void update(int32_t leftTicks, int32_t rightTicks, float dt) {
        if (dt <= 0.0f) {
            // return m_state;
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
        float dLeft  = static_cast<float>(dLeftTicks) * m_metersPerTick;
        float dRight = static_cast<float>(dRightTicks) * m_metersPerTick;

        // 3. Raw wheel linear velocities [m/s]
        float rawVLeft  = dLeft / dt;
        float rawVRight = dRight / dt;

        // 4. Exponential Moving Average (Low-Pass Filter) to remove encoder quantization noise
        m_state.left_wheel_speed  = m_filterAlpha * rawVLeft  + (1.0f - m_filterAlpha) * m_state.left_wheel_speed;
        m_state.right_wheel_speed = m_filterAlpha * rawVRight + (1.0f - m_filterAlpha) * m_state.right_wheel_speed;

        // 5. Forward kinematics (Euler integration for pose)
        float dCenter = 0.5f * (dLeft + dRight);
        float dTheta  = (dRight - dLeft) / m_wheelBase;

        m_state.x += dCenter * std::cos(m_state.theta);
        m_state.y += dCenter * std::sin(m_state.theta);
        m_state.theta = normalizeAngle(m_state.theta + dTheta);
    }

    void reset(float x = 0.0f, float y = 0.0f, float theta = 0.0f) {
        m_isFirstUpdate = true;
        m_state = {x, y, normalizeAngle(theta), 0.0f, 0.0f};
    }

    CommonTypes::RobotState getState() const { return m_state; }
};
