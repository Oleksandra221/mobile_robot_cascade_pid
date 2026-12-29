"""Parametry modelu (plik wspólny – wartości z karty projektu, do uzgodnienia z uczestnikiem 1)."""

r = 0.033      # promień koła [m]
L = 0.28      # rozstaw kół (odległość między kołami) [m]
tau = 0.002     # stała czasowa silnika τ [s]
K = 10.0      # wzmocnienie silnika [(rad/s)/V]
Umax = 6.0    # maksymalne napięcie [V]; u = PWM·Umax, PWM ∈ [−1, 1]
Tp = 0.01     # okres próbkowania [s] (model i pętla wewnętrzna: 100 Hz)
N_outer = 5   # pętla zewnętrzna (kurs) liczona co N_outer kroków → 1/(N_outer·Tp) = 20 Hz
