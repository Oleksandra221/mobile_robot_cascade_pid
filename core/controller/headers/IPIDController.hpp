#ifndef CORE_IPID_CONTROLLER_HPP
#define CORE_IPID_CONTROLLER_HPP

#include "common/Types.hpp"

using namespace CommonTypes;

/* Regulator PID (proporcjonalno-całkująco-różniczkujący) to algorytm sterowania w pętli zamkniętej, 
który automatycznie dopasowuje sygnał sterujący na podstawie uchybu 
— czyli różnicy między wartością zadaną a zmierzoną. */
namespace Controller
{
class IPIDController 
{
    public:
        IPIDController(const PID& pid_params, bool is_angular = false) : m_pid_params(pid_params), m_is_angular(is_angular){};

        void reset();

        Volt update(float setpoint, float measurement, float dt);

    private:
        PID m_pid_params;
        float integral{};
        float prevMeasurement{};
        float prevD{}; // for low pass filter
        bool m_is_angular{};
        bool m_initialized{false};
};
}
#endif // CORE_IPID_CONTROLLER_HPP