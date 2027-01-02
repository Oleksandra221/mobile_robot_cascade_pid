
#ifndef CORE_COMMON_HEADERS_I_MATH_HELPER_HPP
#define CORE_COMMON_HEADERS_I_MATH_HELPER_HPP

#include <cmath>

namespace
{
class IMathHelper
{
    public:
        static float wrapAngle(float angle) {
        // Assumes radians [-pi, pi]. If working in degrees, replace M_PI with 180.0f
        constexpr float PI = 3.14159265358979323846f;
        constexpr float TWO_PI = 2.0f * PI;
        angle = std::fmod(angle + PI, TWO_PI);
        if (angle < 0.0f) {
            angle += TWO_PI;
        }
        return angle - PI;
        }
};
}

#endif // CORE_COMMON_HEADERS_I_MATH_HELPER_HPP