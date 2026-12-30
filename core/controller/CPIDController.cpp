#include "headers/IPIDController.hpp"
#include <cmath>
namespace Controller
{


void IPIDController::reset() {
    integral = 0.0f;
    prevMeasurement = 0.0f;
    prevD = 0.0f;
    m_initialized = false;
}

float wrapAngle(float angle) {
    // Assumes radians [-pi, pi]. If working in degrees, replace M_PI with 180.0f
    constexpr float PI = 3.14159265358979323846f;
    constexpr float TWO_PI = 2.0f * PI;
    angle = std::fmod(angle + PI, TWO_PI);
    if (angle < 0.0f) {
        angle += TWO_PI;
    }
    return angle - PI;
}

Volt IPIDController::update(float setpoint, float measurement, float dt) {
    if (!m_initialized) {
        prevMeasurement = measurement;
        prevD = 0.0f;
        m_initialized = true;
    }

    float error = m_is_angular ? wrapAngle(setpoint - measurement) : (setpoint - measurement);
    float deltaMeas = m_is_angular ? wrapAngle(measurement - prevMeasurement) : (measurement - prevMeasurement);

    // 1. Proportional term
    // For angular loops, keep b = 1.0f to preserve [-pi, pi] circular symmetry
    float pError = m_is_angular ? error : (m_pid_params.P_b * setpoint - measurement);
    float P = m_pid_params.K_p * pError;

    // 2. Derivative-on-measurement with Tustin 1st-order low-pass filter
    float alpha = (2.0f * m_pid_params.tau - dt) / (2.0f * m_pid_params.tau + dt);
    float beta  = (2.0f * m_pid_params.K_d) / (2.0f * m_pid_params.tau + dt);
    float D = alpha * prevD - beta * deltaMeas;

    // 3. Candidate integral term (always uses full error)
    float newIntegral = integral + m_pid_params.K_i * error * dt;
    float uUnsat = P + newIntegral + D;

    // 4. Output clamping + conditional anti-windup
    float u;
    if (uUnsat > m_pid_params.outMax) {
        u = m_pid_params.outMax;
        if (error < 0.0f) {
            integral = newIntegral;
        }
    } else if (uUnsat < m_pid_params.outMin) {
        u = m_pid_params.outMin;
        if (error > 0.0f) {
            integral = newIntegral;
        }
    } else {
        u = uUnsat;
        integral = newIntegral;
    }

    prevMeasurement = measurement;
    prevD = D;

    return u;
}

}