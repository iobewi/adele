#!/usr/bin/env python3
"""Independent DOP853 contact-root references for SIM-04-R1 archive cases.

No production functions are imported. F1/F2, F6 and passive level 2 are
synthetic. Two maximum steps independently localize the first contact root.
"""
from math import cos, sin, tanh, ceil
from scipy.integrate import solve_ivp

# name, F2, mu, initial SI state, command angle, end time (ns)
CASES = [
    ("A", False, 0.12901890216152695,
     [-0.0014630601898446233, 0.0823679701969874, -0.2547253880803886, -1.9538542115641997],
     -0.15062733846409398, 1_980_000),
    ("C", False, 0.047973413397563676,
     [-0.0032243372492486585, -0.034414073465391694, -1.35708871172234, 1.9514864287299778],
     0.007253736138479704, 588_000),
    ("D", True, 0.16195391376591176,
     [-0.006157630770201043, -0.03021207003906238, -1.349126430489973, 1.9300926288637053],
     0.007253736138479704, 588_000),
    ("E", False, 0.02108138008177928,
     [0.0005667898784366066, 0.013290327212826605, 0.22894158218247584, 0.6843734707001942],
     0.040667443231117484, 1_547_000),
]


def dynamics(y, offset, command, passive=True):
    x, theta, velocity, omega = y
    rotor, rate = x / 0.05 - theta, velocity / 0.05 - omega
    speed = abs(rate)
    capacity = (0.3 - 0.015 * speed if speed <= 10
                else max(0.0, 0.0075 * (30.0 - speed)))
    electromagnetic = min(capacity, max(-capacity,
                                         capacity * sin(50 * (command - rotor)) - 0.05 * rate))
    torque = 2 * electromagnetic
    if passive:
        torque -= 2 * (0.03 * sin(200 * rotor) + 0.005 * tanh(rate / 0.01))
    px = offset * cos(theta) + 0.15 * sin(theta)
    pz = 0.15 * cos(theta) - offset * sin(theta)
    force = 0.0
    moment = 0.0
    if offset:
        torque -= 0.005 * rate
        force = -0.2 * velocity - 0.1 * tanh(velocity / 0.01)
        moment = -0.01 * omega
    a, b, c = 2.9, 2 * pz, 0.03 + 2 * (offset**2 + 0.15**2)
    u = torque / 0.05 + force + 2 * px * omega**2
    v = -torque + moment + 2 * 9.80665 * px
    determinant = a * c - b**2
    ax, alpha = (c * u - b * v) / determinant, (a * v - b * u) / determinant
    horizontal = 2.5 * ax + 2 * (pz * alpha - px * omega**2)
    normal = 2.5 * 9.80665 - 2 * (px * alpha + pz * omega**2)
    return [velocity, omega, ax, alpha], horizontal, normal


def root(case, h, passive=True):
    name, f2, mu, initial, command, end = case
    offset = 0.02 if f2 else 0.0

    def rhs(_t, y):
        return dynamics(y, offset, command, passive)[0]

    def contact(_t, y):
        _, horizontal, normal = dynamics(y, offset, command, passive)
        return mu * normal - abs(horizontal)

    contact.direction = -1
    contact.terminal = True
    assert contact(0, initial) > 0
    sol = solve_ivp(rhs, (0, end * 1e-9), initial, method="DOP853",
                    max_step=h, rtol=1e-13, atol=1e-15, events=contact)
    assert sol.success and len(sol.t_events[0]) == 1, name
    return sol.t_events[0][0] * 1e9


if __name__ == "__main__":
    for case in CASES:
        roots = [root(case, h) for h in (0.5e-6, 0.25e-6)]
        assert abs(roots[0] - roots[1]) < 0.1, (case[0], roots)
        print(f"{case[0]} roots={roots} ns, first unsupported tick={ceil(roots[1])}")
    # Exact F2 + F6 without passive motor from SIM-04-R2 repro/main.rs.
    case = ("F2/F6", True, 0.336688523307714,
            [-0.00011371849565336332, 0.004510854442045919,
             -0.012129208596989625, 2.369804043968621],
            0.00738313364145235, 2_241_000)
    roots = [root(case, h, passive=False) for h in (0.5e-6, 0.25e-6)]
    assert abs(roots[0] - roots[1]) < 0.1, (case[0], roots)
    print(f"{case[0]} roots={roots} ns, first unsupported tick={ceil(roots[1])}")
