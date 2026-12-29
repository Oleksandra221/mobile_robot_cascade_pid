#include <cstdint>
#include <cmath>
#include "controller/headers/IDiffDriveController.hpp"
#include "common/Types.hpp"

#if defined(_WIN32) || defined(_WIN64)
    #define EXPORT extern "C" __declspec(dllexport)
#else
    #define EXPORT extern "C" __attribute__((visibility("default")))
#endif

namespace
{
bool isValidPid(const CommonTypes::PID& pid)
{
    return std::isfinite(pid.K_p) && std::isfinite(pid.K_i)
        && std::isfinite(pid.K_d) && std::isfinite(pid.tau) && pid.tau > 0.0f
        && std::isfinite(pid.outMin) && std::isfinite(pid.outMax)
        && pid.outMin <= pid.outMax;
}

bool isValidConfig(const CommonTypes::RobotConfig& config)
{
    return std::isfinite(config.geometry.wheel_radius_m)
        && config.geometry.wheel_radius_m > 0.0f
        && std::isfinite(config.geometry.track_width_m)
        && config.geometry.track_width_m > 0.0f
        && config.geometry.ticks_per_rev > 0
        && isValidPid(config.linear_vel_pid)
        && isValidPid(config.angular_vel_pid);
}
}

EXPORT void* Controller_Create(const CommonTypes::RobotConfig* config)
{
    if (config == nullptr || !isValidConfig(*config)) {
        return nullptr;
    }

    return new Controller::IDiffDriveController(*config);
}

EXPORT int32_t Controller_Update(
    void* handle,
    int32_t leftTicks, int32_t rightTicks,
    float vTarget, float thetaTarget,
    float dt,
    CommonTypes::ControlOutput* outOutput
) {
    if (handle == nullptr || outOutput == nullptr || !std::isfinite(dt) || dt <= 0.0f
        || !std::isfinite(vTarget) || !std::isfinite(thetaTarget)) {
        return 1;
    }

    auto* controller = static_cast<Controller::IDiffDriveController*>(handle);
    controller->update(leftTicks, rightTicks, vTarget, thetaTarget, dt, outOutput);
    return 0;
}

EXPORT void Controller_Reset(void* handle) {
    if (handle == nullptr) return;
    static_cast<Controller::IDiffDriveController*>(handle)->reset();
}

EXPORT void Controller_Destroy(void* handle) {
    delete static_cast<Controller::IDiffDriveController*>(handle);
}
