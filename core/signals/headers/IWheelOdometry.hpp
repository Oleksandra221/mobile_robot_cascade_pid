#ifndef CORE_SIGNALS_HEADERS_I_WHEEL_ODOMETRY_HPP
#define CORE_SIGNALS_HEADERS_I_WHEEL_ODOMETRY_HPP

#include <cstdint>
#include <cmath>
#include "common/Types.hpp"

namespace Odometry
{

class IWheelOdometry {

private:
    // Physical parameters
    CommonTypes::RobotGeometry m_robot_geometry;
    // float m_wheel_radius;    // R [m]
    // float m_wheelBase;      // L [m] distance between wheels
    // float m_metersPerTick;  // Precomputed (2 * pi * R) / PPR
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
    IWheelOdometry(const CommonTypes::RobotGeometry& robot_geometry, float filterAlpha = 0.3f)
        : m_robot_geometry{robot_geometry},
        //   m_metersPerTick((2.0f * static_cast<float>(M_PI) * wheelRadius) / static_cast<float>(ticksPerRev)),
          m_filterAlpha(filterAlpha),
          m_isFirstUpdate(true),
          m_prevLeftTicks(0),
          m_prevRightTicks(0),
          m_state{0.0f, 0.0f, 0.0f, 0.0f, 0.0f} {}

    void update(int32_t leftTicks, int32_t rightTicks, float dt);

    void reset(float x = 0.0f, float y = 0.0f, float theta = 0.0f);

    CommonTypes::RobotState getState() const { return m_state; }
};
}

#endif // CORE_SIGNALS_HEADERS_I_WHEEL_ODOMETRY_HPP