#include "headers/IPIDController.hpp"

namespace Controller
{


void IPIDController::reset()
{
    integral = 0.0f;
    prevMeasurement = 0.0f;
    prevD = 0.0f;
}

Volt IPIDController::update(float setpoint, float measurement, float dt)
{
    float error = setpoint - measurement;

    // 1. Człon P
    float P = m_pid_params.K_p * error;

    // 2. Człon D (liczony z pomiaru z filtrem 1. rzędu)
    float alpha = (2.0f * m_pid_params.tau - dt) / (2.0f * m_pid_params.tau + dt);
    float beta  = (2.0f * m_pid_params.K_d) / (2.0f * m_pid_params.tau + dt);
    float D = alpha * prevD - beta * (measurement - prevMeasurement);

    // 3. Kandydat na nową całkę
    float newIntegral = integral + m_pid_params.K_i * error * dt;
    float uUnsat = P + newIntegral + D;

    // 4. Ograniczenie wyjścia + Anti-Windup (Clamping)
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

    // Aktualizacja stanu
    prevMeasurement = measurement;
    prevD = D;

    return u;
    }

}