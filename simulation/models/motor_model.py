class DCMotor:
    def __init__(self, K: float, tau: float, r: float):
        """
        :param K:   Wzmocnienie statyczne silnika [(rad/s) / jednostkę u_i]
        :param tau: Elektromechaniczna stała czasowa silnika [s]
        :param r:   Promień koła [m]
        """
        self.K = K
        self.tau = tau
        self.r = r
        self.omega = 0.0  # aktualna prędkość kątowa koła [rad/s]

    def step(self, u: float, dt: float) -> tuple[float, float]:
        """
        Przyjmuje u_i wyliczone w C++ Core i zwraca (omega_i, v_i).
        """
        d_omega = (self.K * u - self.omega) / self.tau
        self.omega += d_omega * dt
        v = self.r * self.omega
        return self.omega, v

    def reset(self):
        self.omega = 0.0
