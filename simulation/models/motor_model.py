from dataclasses import dataclass
import math

# This implementation uses sub-stepping (RK4 integration) so the fast electrical time constant 
# (\(\tau_e = L_a / R_a \approx 1\text{–}2\text{ ms}\)) remains numerically stable even 
# if your C++ controller runs at 100 Hz (dt = 0.01 s)
@dataclass
class MotorParams:
    # Electrical parameters (Roborock 370/385-class brushed DC motor)
    v_bat: float = 14.4          # Nominal 4S Li-ion voltage [V]
    r_a: float = 2.4             # Armature resistance [Ohm]
    l_a: float = 0.003           # Armature inductance [H]
    k_e: float = 0.011           # Back-EMF constant [V*s/rad]
    k_t: float = 0.011           # Torque constant [N*m/A]

    # Gearbox & mechanical parameters
    gear_ratio: float = 45.0     # Planetary gearbox reduction N
    efficiency: float = 0.80     # Gearbox mechanical efficiency
    j_eq: float = 0.0018         # Equivalent inertia at wheel [kg*m^2]
    b_eq: float = 0.004          # Viscous friction at wheel [N*m*s/rad]
    tau_coulomb: float = 0.045   # Static/Coulomb friction torque [N*m] (~8-10% PWM deadband)

    # Encoder & wheel geometry
    ticks_per_rev: int = 1000    # Quadrature ticks per wheel revolution
    wheel_radius_m: float = 0.033


class WheelMotorPlant:
    """Simulates one Roborock brushed DC gearmotor + quadrature encoder."""

    def __init__(self, params: MotorParams = MotorParams()):
        self.p = params
        self.current = 0.0       # Armature current i_a [A]
        self.omega = 0.0         # Wheel angular velocity [rad/s]
        self.theta = 0.0         # Continuous wheel angle [rad]
        self._last_ticks = 0     # Last integer encoder count

    def reset(self) -> None:
        self.current = 0.0
        self.omega = 0.0
        self.theta = 0.0
        self._last_ticks = 0

    def _derivatives(self, i_a: float, omega: float, v_app: float) -> tuple[float, float]:
        p = self.p
        # 1. Electrical ODE: di/dt
        back_emf = (p.k_e * p.gear_ratio) * omega
        di_dt = (v_app - p.r_a * i_a - back_emf) / p.l_a

        # 2. Mechanical ODE: d(omega)/dt with Coulomb friction (stiction)
        tau_motor = p.efficiency * (p.k_t * p.gear_ratio) * i_a

        if abs(omega) < 1e-4:
            # Static friction holds wheel still until motor torque exceeds breakaway torque
            if abs(tau_motor) <= p.tau_coulomb:
                tau_friction = tau_motor
            else:
                tau_friction = math.copysign(p.tau_coulomb, tau_motor)
        else:
            tau_friction = p.b_eq * omega + math.copysign(p.tau_coulomb, omega)

        domega_dt = (tau_motor - tau_friction) / p.j_eq
        return di_dt, domega_dt

    def step(self, pwm_duty: float, dt: float, substeps: int = 20) -> int:
        """
        Advances physics by dt seconds for normalized PWM command [-1.0, 1.0].
        Returns integer delta_ticks compatible with C++ WheelOdometry.
        """
        u = max(-1.0, min(1.0, pwm_duty))
        v_app = u * self.p.v_bat
        h = dt / substeps

        # RK4 integration for electrical & mechanical states
        for _ in range(substeps):
            k1_i, k1_w = self._derivatives(self.current, self.omega, v_app)
            k2_i, k2_w = self._derivatives(
                self.current + 0.5 * h * k1_i, self.omega + 0.5 * h * k1_w, v_app
            )
            k3_i, k3_w = self._derivatives(
                self.current + 0.5 * h * k2_i, self.omega + 0.5 * h * k2_w, v_app
            )
            k4_i, k4_w = self._derivatives(
                self.current + h * k3_i, self.omega + h * k3_w, v_app
            )

            self.current += (h / 6.0) * (k1_i + 2 * k2_i + 2 * k3_i + k4_i)
            self.omega += (h / 6.0) * (k1_w + 2 * k2_w + 2 * k3_w + k4_w)
            self.theta += h * self.omega

        # Quantize continuous angle into integer encoder ticks
        total_ticks = math.floor((self.theta / (2.0 * math.pi)) * self.p.ticks_per_rev)
        delta_ticks = total_ticks - self._last_ticks
        self._last_ticks = total_ticks
        return delta_ticks

    @property
    def linear_velocity(self) -> float:
        """Ground-truth wheel linear speed [m/s] for plotting against C++ estimate."""
        return self.omega * self.p.wheel_radius_m
