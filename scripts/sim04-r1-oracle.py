#!/usr/bin/env python3
"""Independent SIM-04-R1 F1/F6 grazing and stiffness references.

Optional development dependency: scipy. No production simulator is imported.
The two DOP853 resolutions must agree before the reference is accepted.
"""
from math import cos, sin, tanh
from scipy.integrate import solve_ivp


def plant(y, *, inertia, phase, detent, friction, smoothing):
    x, theta, velocity, omega = y
    rotor = 20 * x - theta
    rate = 20 * velocity - omega
    speed = abs(rate)
    cap = 0.3 - 0.015 * speed if speed <= 10 else max(0, (30 - speed) * 0.0075)
    em = min(cap, max(-cap, cap * sin(50 * (phase - rotor)) - 0.05 * rate))
    torque = 2 * (em - detent * sin(200 * rotor) - friction * tanh(rate / smoothing))
    a, b, c = 2.5 + inertia / 0.0025, 0.3 * cos(theta), 0.075
    force = 20 * torque + 0.3 * sin(theta) * omega**2
    moment = 2 * 9.80665 * 0.15 * sin(theta) - torque
    determinant = a * c - b * b
    ax = (c * force - b * moment) / determinant
    alpha = (a * moment - b * force) / determinant
    horizontal = 2.5 * ax + 0.3 * (cos(theta) * alpha - sin(theta) * omega**2)
    normal = 2.5 * 9.80665 - 0.3 * (sin(theta) * alpha + cos(theta) * omega**2)
    return [velocity, omega, ax, alpha], horizontal, normal


def solve(initial, duration, max_step, parameters, mu=None):
    def rhs(_time, state):
        return plant(state, **parameters)[0]

    def margin(_time, state):
        _, horizontal, normal = plant(state, **parameters)
        return mu * normal - abs(horizontal)

    margin.terminal = True
    margin.direction = -1
    result = solve_ivp(rhs, (0, duration), initial, method="DOP853", rtol=1e-13,
                       atol=1e-15, max_step=max_step, events=margin if mu is not None else None)
    assert result.success, result.message
    return result


def main():
    initial = [0, 0.0707567511017686, 0.290032493258302, -2.627359388947411]
    params = dict(inertia=0.001, phase=-0.07046531023864983, detent=0.03,
                  friction=0.005, smoothing=0.01)
    roots = [solve(initial, 0.01, step, params, mu=0.280945).t_events[0][0]
             for step in (5e-6, 2.5e-6)]
    assert abs(roots[0] - roots[1]) <= 1e-10
    print("Grazing contact roots (ns):", [t * 1e9 for t in roots])
    for inertia in (0.001, 0.0001):
        params = dict(inertia=inertia, phase=-0.05, detent=0.0,
                      friction=0.05, smoothing=0.001)
        states = [solve([0, 0.05, 0, 0], 0.02, step, params).y[:, -1]
                  for step in (1e-5, 5e-6)]
        assert max(abs(states[0] - states[1])) <= 1e-8
        print(f"Stiff friction inertia={inertia}: {states[1].tolist()}")


if __name__ == "__main__":
    main()
