"""Testy kinematyki napędu różnicowego – sprawdzają zachowanie, nie tylko uruchomienie."""

import math

import pytest

from mobile_robot_cascade_pid.simulation.robot_pid.robot import RobotKinematics


def test_one_step_matches_hand_calculation():
    # Przykład z lekcji: v_L = 0.25, v_P = 0.35, start x = y = θ = 0
    robot = RobotKinematics()
    x, y, theta, v, omega_r = robot.step(vL=0.25, vR=0.35)

    assert v == pytest.approx(0.30)               # (0.35 + 0.25)/2
    assert omega_r == pytest.approx(0.6667, abs=1e-4)  # (0.35 − 0.25)/0.15
    assert x == pytest.approx(0.003)              # 0 + 0.30·cos 0·0.01
    assert y == pytest.approx(0.0)                # 0 + 0.30·sin 0·0.01
    assert theta == pytest.approx(0.006667, abs=1e-6)  # 0 + 0.6667·0.01


def test_equal_wheel_speeds_drive_straight():
    # v_L = v_P → ω_r = 0 → robot jedzie prosto wzdłuż osi x
    robot = RobotKinematics()
    for _ in range(1000):  # 1000 kroków · 0.01 s = 10 s
        x, y, theta, v, omega_r = robot.step(vL=0.3, vR=0.3)

    assert theta == pytest.approx(0.0)
    assert y == pytest.approx(0.0)
    assert x == pytest.approx(3.0)  # 0.3 m/s · 10 s


def test_faster_right_wheel_turns_left():
    # v_P > v_L → ω_r > 0 → θ rośnie, robot skręca w lewo (y > 0)
    robot = RobotKinematics()
    for _ in range(50):
        x, y, theta, v, omega_r = robot.step(vL=0.2, vR=0.4)

    assert omega_r > 0
    assert theta > 0
    assert y > 0


def test_faster_left_wheel_turns_right():
    # v_P < v_L (np. słabszy prawy silnik) → ω_r < 0 → skręt w prawo (y < 0)
    robot = RobotKinematics()
    for _ in range(50):
        x, y, theta, v, omega_r = robot.step(vL=0.3, vR=0.255)

    assert omega_r < 0
    assert theta < 0
    assert y < 0


def test_opposite_wheel_speeds_rotate_in_place():
    # v_L = −v_P → v = 0: robot obraca się w miejscu
    robot = RobotKinematics()
    for _ in range(100):
        x, y, theta, v, omega_r = robot.step(vL=-0.1, vR=0.1)

    assert v == pytest.approx(0.0)
    assert x == pytest.approx(0.0)
    assert y == pytest.approx(0.0)
    assert theta == pytest.approx(1.3333, abs=1e-3)  # 1.333 rad/s · 1 s


def test_constant_speeds_follow_circle():
    # Stałe v, ω_r → ruch po okręgu o promieniu R = v/ω_r.
    # Rozwiązanie dokładne: x = R·sin(ω_r·t), y = R·(1 − cos(ω_r·t)).
    robot = RobotKinematics()
    vL, vR = 0.2, 0.4
    v = (vR + vL) / 2
    omega_r = (vR - vL) / robot.L
    R = v / omega_r  # 0.225 m

    n_steps = 100
    for _ in range(n_steps):
        x, y, theta, *_ = robot.step(vL, vR)

    t = n_steps * robot.Tp
    assert theta == pytest.approx(omega_r * t)
    # Euler jest przybliżeniem – dopuszczamy błąd 2 mm
    assert x == pytest.approx(R * math.sin(omega_r * t), abs=2e-3)
    assert y == pytest.approx(R * (1 - math.cos(omega_r * t)), abs=2e-3)
