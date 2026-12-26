/* file description/purpose: The temporary USB adapter that lets your laptop's Python script talk 
to that engine during simulation.*/

#include <cstdint>
#include "controller/headers/IDiffDriveController.hpp" // Your orchestrator class
#include "common/Types.hpp"

using IDiffDriveController = Controller::IDiffDriveController;
// Cross-platform symbol export macro
#if defined(_WIN32) || defined(_WIN64)
    #define EXPORT extern "C" __declspec(dllexport)
#else
    #define EXPORT extern "C" __attribute__((visibility("default")))
#endif

// 1. Allocates your C++ class and gives Python its memory address (handle)
EXPORT void* Controller_Create(float K_p,
    float K_i, float K_d, float tau, float outMin,
    float outMax) {
       CommonTypes::PID  regulator_params_left_wheel = CommonTypes::PID(K_p, K_i, K_d, tau, outMin, outMax);
    return new IDiffDriveController(regulator_params_left_wheel, regulator_params_left_wheel);
}

// 2. Run one control step and fill the telemetry struct
EXPORT void Controller_Update(
    void* handle,
    int32_t leftTicks, int32_t rightTicks,
    float vTarget, float thetaTarget,
    float dt,
    CommonTypes::CTelemetry* outTelemetry
) {
    if (!handle || !outTelemetry) return;

    auto* ctrl = static_cast<IDiffDriveController*>(handle);
    
    // Assuming DiffDriveController::update returns a struct with these fields
    ctrl->update(leftTicks, rightTicks, vTarget, thetaTarget, dt, outTelemetry);
}

// 3. Reset internal states (useful when comparing P vs PI vs PID in one script)
EXPORT void Controller_Reset(void* handle) {
    if (!handle) return;
    static_cast<IDiffDriveController*>(handle)->reset();
}

// 4. Free memory
EXPORT void Controller_Destroy(void* handle) {
    delete static_cast<IDiffDriveController*>(handle);
}
