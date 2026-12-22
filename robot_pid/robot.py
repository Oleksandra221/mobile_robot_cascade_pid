"""Kinematyka napędu różnicowego: z prędkości kół liczymy, gdzie jest robot.

Prawe koło w kodzie to vR (w karcie v_P).
"""

import math

from robot_pid import params


class RobotKinematics:
    def __init__(self, L=params.L, Tp=params.Tp, x0=0.0, y0=0.0, theta0=0.0):
        self.L = L
        self.Tp = Tp

        # stan robota: pozycja [m] i kurs [rad]
        self.x = x0
        self.y = y0
        self.theta = theta0

    def step(self, vL, vR):
        """Jeden krok o Tp. Zwraca nowe x, y, theta oraz v i omega_r."""
        v = (vR + vL) / 2              # v = (v_P + v_L)/2
        omega_r = (vR - vL) / self.L   # ω_r = (v_P − v_L)/L, dodatnie = w lewo

        # Euler: x i y liczymy ze starego kąta θ(n), dlatego zapamiętujemy go przed zmianą
        theta_n = self.theta

        self.x += v * math.cos(theta_n) * self.Tp   # x(n+1) = x(n) + v·cos θ(n)·Tp
        self.y += v * math.sin(theta_n) * self.Tp   # y(n+1) = y(n) + v·sin θ(n)·Tp
        self.theta = theta_n + omega_r * self.Tp    # θ(n+1) = θ(n) + ω_r·Tp

        return self.x, self.y, self.theta, v, omega_r
