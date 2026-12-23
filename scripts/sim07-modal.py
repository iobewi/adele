#!/usr/bin/env python3
"""Exploratory smooth local sampled-data surrogate; not a C2 verdict.

F1 treats the vanishing-amplitude slew interval as a constraint impulse,
including its integrated accelerometer response. F6 linearizes the enabled
phase spring and relative-field damping at upright. Both use the nominal IMU
analog filters, fully confident estimator update and 109 us command latency.
Requires numpy and scipy. Integer rounding and supervisory switching are not
modeled here and must be checked with the real production loop.
"""
import argparse
import json
import numpy as np
from scipy.linalg import eig as eigensystem, expm

T = 1 / 416
LATENCY = 109e-6
R, A, B, C, G, GRAVITY, SZ = 0.05, 2.9, 0.3, 0.075, 2.941995, 9.80665, 0.1
TA, TG = 1 / (2 * np.pi * 200), 1 / (2 * np.pi * 135.9)
D, E = A * R**2 + 2 * B * R + C, R * (A * R + B)
CONVERSION = 360000 / 3200


def plant(fixture):
    if fixture == 'F1':
        # x, theta, omega, rate, accel-filter, gyro-filter
        m = np.zeros((6, 6))
        m[0, 2:4] = R
        m[1, 2] = 1
        m[2, 1] = G / D
        m[4, 1] = ((R + SZ) * G / D - GRAVITY) / TA
        m[4, 4], m[5, 2], m[5, 5] = -1 / TA, 1 / TG, -1 / TG
        return m, 3, 4, 5
    # x, v, theta, omega, field, rate, accel-filter, gyro-filter
    m = np.zeros((8, 8))
    torque = 30 * np.array([-1 / R, 0, 1, 0, 1, 0, 0, 0.])
    torque += 0.1 * np.array([0, -1 / R, 0, 1, 0, 1, 0, 0.])
    rhs = np.vstack([torque / R, -torque])
    rhs[1, 2] += G
    xdd, tdd = np.linalg.solve([[A, B], [B, C]], rhs)
    m[0, 1], m[2, 3], m[4, 5] = 1, 1, 1
    m[1], m[3] = xdd, tdd
    m[6] = (xdd + SZ * tdd) / TA
    m[6, 2] -= GRAVITY / TA
    m[6, 6], m[7, 3], m[7, 7] = -1 / TA, 1 / TG, -1 / TG
    return m, 5, 6, 7


def map_factory(fixture, gains):
    m, ui, ai, gi = plant(fixture)
    n = len(m)
    kp, ki, kd = np.array(gains) * CONVERSION / 1e6
    alpha = T / (0.5 + T)
    pre, post = expm(m * LATENCY), expm(m * (T - LATENCY))

    def apply(state, integrate):
        x = state[:n].copy()
        est = (1 - alpha) * (state[n] + T * x[gi]) - alpha * x[ai] / GRAVITY
        integral = state[n + 1] + T * est
        request = kp * est + ki * integral + kd * x[gi]
        x = integrate(x, True)
        if fixture == 'F1':
            delta = request - x[ui]
            domega = -E / D * delta
            x[2] += domega
            x[ai] += (R * (delta + domega) + SZ * domega) / TA
        x[ui] = request
        x = integrate(x, False)
        return np.r_[x, est, integral]

    def exact(x):
        return apply(x, lambda v, before: (pre if before else post) @ v)

    def fd_path(x):
        def rk(v, before):
            duration = LATENCY if before else T - LATENCY
            h = duration / 256
            for _ in range(256):
                k1 = m @ v
                k2 = m @ (v + h * k1 / 2)
                k3 = m @ (v + h * k2 / 2)
                k4 = m @ (v + h * k3)
                v = v + h * (k1 + 2*k2 + 2*k3 + k4) / 6
            return v
        return apply(x, rk)
    return n + 2, exact, fd_path


def evaluate(fixture, gains, check_fd=False):
    n, exact, fd_path = map_factory(fixture, gains)
    eye = np.eye(n)
    j = np.column_stack([exact(e) for e in eye])
    eig, left, right = eigensystem(j, left=True, right=True)
    neutral = np.abs(eig - 1) < 1e-6
    # For PD, the disconnected integral coordinate is an additional neutral
    # mode. It is not a valid candidate and must also have an unstable pole.
    max_non_neutral = float(np.max(np.abs(eig[~neutral])))
    condition = [float(1 / abs(np.vdot(left[:, i], right[:, i])))
                 for i in range(n) if not neutral[i]]
    translation = np.zeros(n)
    translation[0] = 1
    if fixture == "F6":
        translation[4] = 1 / R
    chain_error = None
    if gains[1] > 0:
        velocity = np.zeros(n)
        velocity[3 if fixture == "F1" else 5] = 1
        if fixture == "F6":
            velocity[1] = R
        velocity[-1] = 1 / (gains[1] * CONVERSION / 1e6)
        chain_error = float(np.max(np.abs((j - eye) @ velocity - R*T*translation)))
    jac_error = None
    gain_sensitivity = None
    if check_fd:
        gain_sensitivity = []
        for k in range(3):
            for scale in (0.999, 1.001):
                perturbed = list(gains)
                perturbed[k] *= scale
                result = evaluate(fixture, perturbed)
                gain_sensitivity.append({"gain_index": k, "scale": scale,
                                         "max_non_neutral": result["max_non_neutral"]})
        h = 1e-5
        numeric = np.column_stack([(fd_path(h*e)-fd_path(-h*e))/(2*h) for e in eye])
        mask = np.abs(j) > 1e-8
        jac_error = {'relative': float(np.max(np.abs((numeric[mask]-j[mask])/j[mask]))),
                     'zero_absolute': float(np.max(np.abs(numeric[~mask]-j[~mask])))}
    return {'fixture': fixture, 'gain_numerators': gains, 'neutral_count': int(neutral.sum()),
            'max_non_neutral': max_non_neutral, 'limit': float(np.exp(-0.2*T)),
            'poles': [[float(z.real), float(z.imag)] for z in eig], 'jacobian': jac_error,
            'translation_residual': float(np.max(np.abs((j-eye) @ translation))),
            'velocity_chain_residual': chain_error, 'max_non_neutral_condition': max(condition),
            'gain_sensitivity': gain_sensitivity,
            'exploratory_pass': bool(neutral.sum() == 2 and max_non_neutral <= np.exp(-0.2*T))}


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('fixture', choices=['F1', 'F6'])
    p.add_argument('kp', type=int)
    p.add_argument('ki', type=int)
    p.add_argument('kd', type=int)
    args = p.parse_args()
    print(json.dumps(evaluate(args.fixture, [args.kp, args.ki, args.kd], True), indent=2))


if __name__ == '__main__':
    main()
