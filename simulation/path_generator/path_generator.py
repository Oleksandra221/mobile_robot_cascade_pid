import math
from dataclasses import dataclass
from typing import Callable


@dataclass(frozen=True)
class Setpoint:
    """Target reference command fed into C++ DiffDriveController."""
    v_ref: float      # Desired linear velocity [m/s]
    theta_ref: float  # Desired world heading angle [rad]


SetpointFn = Callable[[float], Setpoint]


def speed_step_profile(
    t_step: float = 0.5,
    v_target: float = 0.30,
    theta_target: float = 0.0,
) -> SetpointFn:
    """
    1. Inner-Loop Step Response Test:
       Robot starts at rest, then jumps to v_target at t = t_step.
       Ideal for measuring rise time, overshoot, and settling time of wheel velocity PID.
    """
    def get_setpoint(t: float) -> Setpoint:
        v = v_target if t >= t_step else 0.0
        return Setpoint(v_ref=v, theta_ref=theta_target)

    return get_setpoint


def heading_turn_profile(
    v_cruise: float = 0.25,
    t_turn: float = 2.5,
    turn_angle_deg: float = 90.0,
) -> SetpointFn:
    """
    2. Outer-Loop Cascade Step Test:
       Drives straight at v_cruise, then commands a sharp heading step at t = t_turn.
       Tests how outer heading PID generates omega_cmd without saturating inner wheel PIDs.
    """
    target_rad = math.radians(turn_angle_deg)

    def get_setpoint(t: float) -> Setpoint:
        theta = target_rad if t >= t_turn else 0.0
        return Setpoint(v_ref=v_cruise, theta_ref=theta)

    return get_setpoint


def s_curve_profile(
    v_cruise: float = 0.25,
    amplitude_deg: float = 45.0,
    period_s: float = 6.0,
) -> SetpointFn:
    """
    3. Smooth Continuous Tracking Test:
       Sinusoidal heading reference after a 0.5s startup ramp.
       Evaluates phase lag and dynamic tracking error of the cascade controller.
    """
    amp_rad = math.radians(amplitude_deg)
    omega_wave = (2.0 * math.pi) / period_s

    def get_setpoint(t: float) -> Setpoint:
        if t < 0.5:
            return Setpoint(v_ref=0.0, theta_ref=0.0)
        theta = amp_rad * math.sin(omega_wave * (t - 0.5))
        return Setpoint(v_ref=v_cruise, theta_ref=theta)

    return get_setpoint


def cleaning_zigzag_profile(
    v_cruise: float = 0.28,
    lane_duration: float = 3.5,
    turn_duration: float = 1.5,
) -> SetpointFn:
    """
    4. Floor-Cleaning Robot Coverage Pattern (Boustrophedon / Zigzag):
       Simulates parallel cleaning passes with 180-degree U-turns at room edges.
    """
    # Sequence of (duration_s, v_ref, theta_ref)
    segments = [
        (0.5,           0.0,      0.0),              # Initial settle
        (lane_duration, v_cruise, 0.0),              # Pass 1: East (0 deg)
        (turn_duration, 0.12,     math.pi / 2.0),    # Turn 1a: North (90 deg)
        (turn_duration, 0.12,     math.pi),          # Turn 1b: West (180 deg)
        (lane_duration, v_cruise, math.pi),          # Pass 2: West (180 deg)
        (turn_duration, 0.12,     math.pi / 2.0),    # Turn 2a: North (90 deg)
        (turn_duration, 0.12,     0.0),              # Turn 2b: East (0 deg)
        (lane_duration, v_cruise, 0.0),              # Pass 3: East (0 deg)
        (1.0,           0.0,      0.0),              # Stop at end
    ]

    def get_setpoint(t: float) -> Setpoint:
        elapsed = 0.0
        for duration, v, theta in segments:
            if t < elapsed + duration:
                return Setpoint(v_ref=v, theta_ref=theta)
            elapsed += duration
        return Setpoint(v_ref=0.0, theta_ref=0.0)

    return get_setpoint


# --- Quick standalone preview ---
if __name__ == "__main__":
    profile = heading_turn_profile(v_cruise=0.25, t_turn=2.0, turn_angle_deg=90.0)
    for step in range(8):
        t_now = step * 0.5
        sp = profile(t_now)
        print(f"t={t_now:4.1f}s -> v_ref={sp.v_ref:.2f} m/s, theta_ref={math.degrees(sp.theta_ref):5.1f} deg")
