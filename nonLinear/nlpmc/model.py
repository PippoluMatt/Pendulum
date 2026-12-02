"""Furuta pendulum dynamics (lumped model, README §4.3-4.4).

State x = [theta, alpha, theta_dot, alpha_dot]; control u = theta_ddot.
This matches ``furuta/include/furuta/lqr.hpp`` (the balance controller works
in arm acceleration) and the firmware chain ``theta_ddot -> tau -> V``.

Equations (``dynamics.hpp``):

    M(q) qdd + h(q, qd) + G(q) = [tau, 0]^T

    M = [[J0 + J2 sin^2(a),  c cos(a)],
         [c cos(a),          J2      ]]
    h = [-c sin(a) ad^2 + J2 sin(2a) thd ad + b1 thd,
         -0.5 J2 sin(2a) thd^2 + b2 ad]
    G = [0, m2 g l2 sin(a)]^T

With the passive hinge the second equation gives alpha_ddot as a function of
the commanded arm acceleration theta_ddot.
"""

from __future__ import annotations

import numpy as np

from .params import FurutaParams


def mass_matrix(alpha: float, p: FurutaParams) -> np.ndarray:
    s = np.sin(alpha)
    c = np.cos(alpha)
    return np.array([[p.J0 + p.J2 * s * s, p.coupling * c],
                     [p.coupling * c, p.J2]])


def bias_forces(alpha: float, theta_dot: float, alpha_dot: float,
                p: FurutaParams) -> np.ndarray:
    s = np.sin(alpha)
    s2 = np.sin(2.0 * alpha)
    return np.array([
        -p.coupling * s * alpha_dot * alpha_dot
        + p.J2 * s2 * theta_dot * alpha_dot + p.b1 * theta_dot,
        -0.5 * p.J2 * s2 * theta_dot * theta_dot + p.b2 * alpha_dot,
    ])


def gravity_vector(alpha: float, p: FurutaParams) -> np.ndarray:
    return np.array([0.0, p.gravity_torque * np.sin(alpha)])


def solve_acceleration(alpha: float, theta_dot: float, alpha_dot: float,
                       tau: float, p: FurutaParams, dist_alpha: float = 0.0) -> np.ndarray:
    """qdd from the applied arm torque (plus an optional hinge disturbance)."""
    rhs = -bias_forces(alpha, theta_dot, alpha_dot, p) - gravity_vector(alpha, p)
    rhs += np.array([tau, dist_alpha])
    return np.linalg.solve(mass_matrix(alpha, p), rhs)


def torque_for_arm_acceleration(alpha: float, theta_dot: float, alpha_dot: float,
                                theta_ddot: float, p: FurutaParams) -> float:
    """Inverse dynamics: torque needed to impose theta_ddot at passive hinge.

    Exact inversion of ``solve_acceleration`` (README §8, path A), including
    the reaction alpha_ddot = -(M21 theta_ddot + h2 + G2)/M22.
    """
    M = mass_matrix(alpha, p)
    b = bias_forces(alpha, theta_dot, alpha_dot, p)
    g = gravity_vector(alpha, p)
    alpha_ddot = -(M[1, 0] * theta_ddot + b[1] + g[1]) / M[1, 1]
    return M[0, 0] * theta_ddot + M[0, 1] * alpha_ddot + b[0] + g[0]


def state_derivative(x: np.ndarray, theta_ddot: float, p: FurutaParams) -> np.ndarray:
    """xdot = f(x, u) with u = theta_ddot (the NMPC prediction model)."""
    alpha, theta_dot, alpha_dot = x[1], x[2], x[3]
    M21 = p.coupling * np.cos(alpha)
    h2 = -0.5 * p.J2 * np.sin(2.0 * alpha) * theta_dot * theta_dot + p.b2 * alpha_dot
    g2 = p.gravity_torque * np.sin(alpha)
    alpha_ddot = -(M21 * theta_ddot + h2 + g2) / p.J2
    return np.array([theta_dot, alpha_dot, theta_ddot, alpha_ddot])


def rk4_step(x: np.ndarray, theta_ddot: float, dt: float, p: FurutaParams,
             substeps: int = 1) -> np.ndarray:
    """One RK4 step at constant theta_ddot (zero-order hold)."""
    h = dt / substeps
    for _ in range(substeps):
        k1 = state_derivative(x, theta_ddot, p)
        k2 = state_derivative(x + 0.5 * h * k1, theta_ddot, p)
        k3 = state_derivative(x + 0.5 * h * k2, theta_ddot, p)
        k4 = state_derivative(x + h * k3, theta_ddot, p)
        x = x + h / 6.0 * (k1 + 2.0 * k2 + 2.0 * k3 + k4)
    return x


def state_derivative_tau(x: np.ndarray, tau: float, dist_alpha: float,
                         p: FurutaParams) -> np.ndarray:
    """xdot with a directly applied arm torque and a hinge disturbance."""
    dd = solve_acceleration(x[1], x[2], x[3], tau, p, dist_alpha)
    return np.array([x[2], x[3], dd[0], dd[1]])


def rk4_step_tau(x: np.ndarray, tau: float, dist_alpha: float, dt: float,
                 p: FurutaParams, substeps: int = 1) -> np.ndarray:
    """One RK4 step at constant arm torque (zero-order hold)."""
    h = dt / substeps
    for _ in range(substeps):
        k1 = state_derivative_tau(x, tau, dist_alpha, p)
        k2 = state_derivative_tau(x + 0.5 * h * k1, tau, dist_alpha, p)
        k3 = state_derivative_tau(x + 0.5 * h * k2, tau, dist_alpha, p)
        k4 = state_derivative_tau(x + h * k3, tau, dist_alpha, p)
        x = x + h / 6.0 * (k1 + 2.0 * k2 + 2.0 * k3 + k4)
    return x


def pendulum_energy(alpha: float, alpha_dot: float, p: FurutaParams) -> float:
    """E = 0.5 J2 ad^2 + m2 g l2 (1 - cos a); 0 hanging, E* upright."""
    return 0.5 * p.J2 * alpha_dot * alpha_dot + p.gravity_torque * (1.0 - np.cos(alpha))


def upright_error(alpha: float) -> float:
    """Wrap(alpha - pi) to (-pi, pi]."""
    return (alpha - np.pi + np.pi) % (2.0 * np.pi) - np.pi


def linearize_upright(p: FurutaParams,
                      q_diag: tuple = (1.0, 100.0, 1.0, 1.0),
                      r: float = 0.1):
    """Continuous linearization at alpha = pi with input theta_ddot.

    Matches ``furuta/tools/lqr_design.cpp``.  Returns (A, B, Q, R).
    """
    A = np.zeros((4, 4))
    A[0, 2] = A[1, 3] = 1.0
    A[3, 1] = p.gravity_torque / p.J2
    A[3, 3] = -p.b2 / p.J2
    B = np.array([[0.0], [0.0], [1.0], [p.coupling / p.J2]])
    Q = np.diag(q_diag)
    R = np.array([[r]])
    return A, B, Q, R
