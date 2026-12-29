import models.motor_model

import ctypes
import math
import platform
from pathlib import Path
import matplotlib.pyplot as plt

from models.motor_model import MotorParams, WheelMotorPlant
from path_generator.path_generator import (
    speed_step_profile,
    heading_turn_profile,
    s_curve_profile,
    cleaning_zigzag_profile,
)
from robot_pid.robot import RobotKinematics


# ==============================================================================
# 1. C ABI Structs (Must match core/common/Types.hpp & core/bridge/CBridge.hpp)
# ==============================================================================
class RobotGeometryC(ctypes.Structure):
    _fields_ = [
        ("wheel_radius_m", ctypes.c_float),
        ("track_width_m", ctypes.c_float),
        ("ticks_per_rev", ctypes.c_int32),
    ]


class PIDConfigC(ctypes.Structure):
    _fields_ = [
        ("K_p", ctypes.c_float),
        ("K_i", ctypes.c_float),
        ("K_d", ctypes.c_float),
        ("tau", ctypes.c_float),
        ("outMin", ctypes.c_float),
        ("outMax", ctypes.c_float),
    ]


class RobotConfigC(ctypes.Structure):
    _fields_ = [
        ("geometry", RobotGeometryC),
        ("linear_vel_pid", PIDConfigC),
        ("angular_vel_pid", PIDConfigC),
    ]


class ControlOutputC(ctypes.Structure):
    _fields_ = [
        ("u_left", ctypes.c_float),      # Normalized PWM [-1.0, 1.0]
        ("u_right", ctypes.c_float),     # Normalized PWM [-1.0, 1.0]
        ("est_x", ctypes.c_float),       # C++ odometry X [m]
        ("est_y", ctypes.c_float),       # C++ odometry Y [m]
        ("est_theta", ctypes.c_float),   # C++ odometry heading [rad]
        ("est_v_left", ctypes.c_float),  # C++ estimated left wheel speed [m/s]
        ("est_v_right", ctypes.c_float), # C++ estimated right wheel speed [m/s]
    ]


# ==============================================================================
# 2. Load Compiled C++ Core Shared Library
# ==============================================================================
def load_cpp_bridge() -> ctypes.CDLL:
    project_root = Path(__file__).resolve().parent.parent
    build_dir = project_root / "lib"

    system = platform.system()
    if system == "Windows":
        lib_name = "diff_drive_core.dll"
    # elif system == "Darwin":
    #     lib_name = "libdiff_drive_core.dylib"
    else:
        lib_name = "libdiffdrive.so"

    lib_path = build_dir / lib_name
    if not lib_path.exists():
        raise FileNotFoundError(
            f"Compiled C++ library not found at {lib_path}. "
            "Build CMake project first (cmake -B build && cmake --build build)."
        )

    lib = ctypes.CDLL(str(lib_path))

    lib.Controller_Create.argtypes = [ctypes.POINTER(RobotConfigC)]
    lib.Controller_Create.restype = ctypes.c_void_p

    lib.Controller_Update.argtypes = [
        ctypes.c_void_p,
        ctypes.c_int32,  # delta_ticks_left
        ctypes.c_int32,  # delta_ticks_right
        ctypes.c_float,  # v_ref [m/s]
        ctypes.c_float,  # theta_ref [rad]
        ctypes.c_float,  # dt [s]
        ctypes.POINTER(ControlOutputC),
    ]
    lib.Controller_Update.restype = ctypes.c_int32

    lib.Controller_Reset.argtypes = [ctypes.c_void_p]
    lib.Controller_Reset.restype = None

    lib.Controller_Destroy.argtypes = [ctypes.c_void_p]
    lib.Controller_Destroy.restype = None

    return lib


# ==============================================================================
# 3. Main Simulation Loop
# ==============================================================================
def run_simulation(duration_s: float = 12.0, dt: float = 0.01):
    # --- Shared Physical Constants ---
    wheel_radius = 0.033   # 33 mm Roborock wheel radius
    track_width = 0.280    # 280 mm wheelbase
    ticks_per_rev = 1000

    # --- Initialize C++ Controller ---
    bridge = load_cpp_bridge()
    cfg = RobotConfigC(
        geometry=RobotGeometryC(
            wheel_radius_m=wheel_radius,
            track_width_m=track_width,
            ticks_per_rev=ticks_per_rev,
        ),
        linear_vel_pid=PIDConfigC(
            K_p=2.2, K_i=8.5, K_d=0.01, tau=0.05, outMin=-1.0, outMax=1.0
        ),
        angular_vel_pid=PIDConfigC(
            K_p=4.0, K_i=0.2, K_d=0.15, tau=0.05, outMin=-2.5, outMax=2.5
        ),
    )
    controller = bridge.Controller_Create(ctypes.byref(cfg))
    if not controller:
        raise ValueError("Controller_Create rejected the robot configuration")

    # --- Initialize Simulated Left & Right Roborock Motors ---
    left_params = MotorParams(wheel_radius_m=wheel_radius, ticks_per_rev=ticks_per_rev)
    # Add slight +5% resistance asymmetry on right motor to test disturbance rejection
    right_params = MotorParams(
        wheel_radius_m=wheel_radius, ticks_per_rev=ticks_per_rev, r_a=2.52
    )
    left_motor = WheelMotorPlant(left_params)
    right_motor = WheelMotorPlant(right_params)

    # --- Choose Test Profile from path_generator.py ---
    # Swap between: speed_step_profile(), heading_turn_profile(), s_curve_profile(), cleaning_zigzag_profile()
    get_setpoint = cleaning_zigzag_profile(v_cruise=0.28)

    # --- Initial States (t = 0) ---
    u_left, u_right = 0.0, 0.0

    # --- Telemetry Logs ---
    history = {
        "t": [],
        "v_ref": [], "true_v": [], "est_v": [],
        "theta_ref": [], "true_theta": [], "est_theta": [],
        "u_left": [], "u_right": [],
        "true_x": [], "true_y": [],
        "est_x": [], "est_y": [],
    }

    steps = int(duration_s / dt)
    FK_sim = RobotKinematics(L=track_width, Tp=dt)
    try:
        for k in range(steps):
            t = k * dt
            sp = get_setpoint(t)

            # 1. Step DC Motor Physics -> Integer Encoder Tick Deltas
            dl = left_motor.step(u_left, dt)
            dr = right_motor.step(u_right, dt)

            # 2. Update Ground-Truth 2D Pose
            v_l = left_motor.linear_velocity
            v_r = right_motor.linear_velocity
            x_true, y_true, theta_true, v_true, _ = FK_sim.step(v_l, v_r)

            # 3. Step C++ Cascade PID & Odometry Core
            out = ControlOutputC()
            status = bridge.Controller_Update(
                controller, dl, dr, sp.v_ref, sp.theta_ref, dt, ctypes.byref(out)
            )
            if status != 0:
                raise RuntimeError(f"Controller_Update failed with status {status}")
            u_left = out.u_left
            u_right = out.u_right
            v_est = 0.5 * (out.est_v_right + out.est_v_left)

            # 4. Log Data
            history["t"].append(t)
            history["v_ref"].append(sp.v_ref)
            history["true_v"].append(v_true)
            history["est_v"].append(v_est)
            history["theta_ref"].append(math.degrees(sp.theta_ref))
            history["true_theta"].append(math.degrees(theta_true))
            history["est_theta"].append(math.degrees(out.est_theta))
            history["u_left"].append(u_left)
            history["u_right"].append(u_right)
            history["true_x"].append(x_true)
            history["true_y"].append(y_true)
            history["est_x"].append(out.est_x)
            history["est_y"].append(out.est_y)
    finally:
        bridge.Controller_Destroy(controller)

    plot_results(history)


# ==============================================================================
# 4. Visualization for Control Analysis
# ==============================================================================
def plot_results(h: dict) -> None:
    fig, axs = plt.subplots(2, 2, figsize=(13, 9))
    fig.suptitle("Cascade PID Differential Drive Simulation (C++ Core + Python Plant)", fontsize=13)

    # 1. Linear Velocity Tracking (Inner Loop)
    axs[0, 0].plot(h["t"], h["v_ref"], "k--", label="Setpoint v_ref")
    axs[0, 0].plot(h["t"], h["true_v"], "b-", label="Ground Truth v")
    axs[0, 0].plot(h["t"], h["est_v"], "r:", label="C++ Odometry v")
    axs[0, 0].set_title("Linear Velocity Tracking [m/s]")
    axs[0, 0].set_xlabel("Time [s]")
    axs[0, 0].set_ylabel("Velocity [m/s]")
    axs[0, 0].grid(True)
    axs[0, 0].legend()

    # 2. Heading Angle Tracking (Outer Loop)
    axs[0, 1].plot(h["t"], h["theta_ref"], "k--", label="Setpoint theta_ref")
    axs[0, 1].plot(h["t"], h["true_theta"], "b-", label="Ground Truth theta")
    axs[0, 1].plot(h["t"], h["est_theta"], "r:", label="C++ Odometry theta")
    axs[0, 1].set_title("Heading Angle Tracking [deg]")
    axs[0, 1].set_xlabel("Time [s]")
    axs[0, 1].set_ylabel("Heading [deg]")
    axs[0, 1].grid(True)
    axs[0, 1].legend()

    # 3. Control Effort (Normalized PWM Duty Cycle)
    axs[1, 0].plot(h["t"], h["u_left"], label="PWM Left (u_L)")
    axs[1, 0].plot(h["t"], h["u_right"], label="PWM Right (u_R)")
    axs[1, 0].set_title("Motor PWM Control Signals [-1, 1]")
    axs[1, 0].set_xlabel("Time [s]")
    axs[1, 0].set_ylabel("Duty Cycle")
    axs[1, 0].set_ylim(-1.1, 1.1)
    axs[1, 0].grid(True)
    axs[1, 0].legend()

    # 4. 2D XY Floor Trajectory
    axs[1, 1].plot(h["true_x"], h["true_y"], "b-", linewidth=2, label="True Trajectory")
    axs[1, 1].plot(h["est_x"], h["est_y"], "r--", linewidth=1.5, label="C++ Odometry Estimate")
    axs[1, 1].scatter([0], [0], color="green", zorder=5, label="Start (0,0)")
    axs[1, 1].set_title("2D Floor Trajectory [m]")
    axs[1, 1].set_xlabel("X [m]")
    axs[1, 1].set_ylabel("Y [m]")
    axs[1, 1].axis("equal")
    axs[1, 1].grid(True)
    axs[1, 1].legend()

    plt.tight_layout()
    plt.show()


if __name__ == "__main__":
    run_simulation(duration_s=13.0, dt=0.01)


# def main():
#     left_motor = WheelMotorPlant()
#     right_motor = WheelMotorPlant()
    
#     FK_sim = RobotKinematics()
#     # initial state
#     u_l = 0.0
#     u_r = 0.0
#     start_timepoint = 0.0 # ms
#     step = 1000 # ms
#     end_timepoint = 60000 # ms 60 s
#     dt = 0
    
#     dl = left_motor.step(u_l, dt)
#     dr = right_motor.step(u_r, dt)
    
#     FK_sim.step(left_motor.linear_velocity(), right_motor.linear_velocity())
    
#     # mainloop
    
#     while (dt <= end_timepoint):
#         dt = start_timepoint + step
#         dl = left_motor.step(u_l, dt)
#         dr = right_motor.step(u_r, dt)