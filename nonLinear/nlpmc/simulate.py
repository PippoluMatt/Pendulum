"""Closed-loop simulation of the NLPMC on the nonlinear Furuta model.

The plant is integrated with RK4 (h = 0.2 ms) under a zero-order-hold arm
acceleration.  The NMPC command is realized through the same chain as the
firmware (README §8, path A): theta_ddot -> tau -> i -> V with a voltage
limit, so the actuator saturation seen by the controller is physical.

Disturbances are generalized torques: ``alpha_torque`` acts on the pendulum
hinge (a finger flick), ``theta_torque`` on the arm axis.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from .controller import NlpmcController
from .model import (pendulum_energy, rk4_step_tau, torque_for_arm_acceleration,
                    upright_error)
from .params import DEFAULT_ACTUATOR, DEFAULT_PARAMS, ActuatorParams, FurutaParams


@dataclass
class Disturbance:
    """Constant generalized torque active on ``[start, end)`` [s, N m]."""

    start: float
    end: float
    alpha_torque: float = 0.0
    theta_torque: float = 0.0


@dataclass
class Trace:
    t: np.ndarray
    x: np.ndarray          # columns: theta, alpha, theta_dot, alpha_dot
    u: np.ndarray          # commanded arm acceleration [rad/s^2]
    tau: np.ndarray        # applied arm torque including disturbance [N m]
    voltage: np.ndarray    # motor voltage after the firmware limit [V]
    energy: np.ndarray     # pendulum energy [J]
    up_err: np.ndarray     # wrap(alpha - pi)

    def index_at(self, t: float) -> int:
        return int(np.searchsorted(self.t, t))

    def capture_time(self, angle_tol: float = 0.10, speed_tol: float = 2.0,
                     hold: float = 0.10) -> float | None:
        """First time |up_err| < angle_tol and |alpha_dot| < speed_tol (held)."""
        ok = (np.abs(self.up_err) < angle_tol) & (np.abs(self.x[:, 3]) < speed_tol)
        return _first_sustained(self.t, ok, hold)

    def settle_time(self, angle_tol: float = 0.02, speed_tol: float = 0.5,
                    hold: float = 0.5) -> float | None:
        ok = (np.abs(self.up_err) < angle_tol) & (np.abs(self.x[:, 3]) < speed_tol)
        return _first_sustained(self.t, ok, hold)

    def return_time(self, t_from: float, angle_tol: float = 0.10,
                    speed_tol: float = 2.0, hold: float = 0.10) -> float | None:
        """Recovery time measured from ``t_from`` (None if never captures)."""
        i0 = self.index_at(t_from)
        ok = (np.abs(self.up_err[i0:]) < angle_tol) & (np.abs(self.x[i0:, 3]) < speed_tol)
        first = _first_sustained(self.t[i0:], ok, hold)
        return None if first is None else first - self.t[i0]

    def max_abs(self, column: int) -> float:
        return float(np.max(np.abs(self.x[:, column])))


def _first_sustained(t: np.ndarray, ok: np.ndarray, hold: float) -> float | None:
    if not np.any(ok):
        return None
    start = None
    for i, flag in enumerate(ok):
        if flag and start is None:
            start = t[i]
        elif not flag and start is not None:
            if t[i] - start >= hold:
                return start
            start = None
    if start is not None and t[-1] - start >= hold:
        return start
    return None


def simulate(controller: NlpmcController,
             x0: tuple,
             duration: float,
             disturbances: tuple[Disturbance, ...] = (),
             dt_ctrl: float | None = None,
             h_plant: float = 2.0e-4,
             params: FurutaParams = DEFAULT_PARAMS,
             actuator: ActuatorParams = DEFAULT_ACTUATOR,
             voltage_limit: bool = True) -> Trace:
    """Run the closed loop and return the sampled trajectory."""
    dt_ctrl = controller.dt if dt_ctrl is None else dt_ctrl
    controller.reset(x0)
    x = np.asarray(x0, dtype=float).copy()
    t = 0.0

    times, states, commands, torques, voltages = [], [], [], [], []
    while t < duration - 1e-12:
        u_cmd = controller.command(x)
        t_next = min(t + dt_ctrl, duration)
        while t < t_next - 1e-12:
            step = min(h_plant, t_next - t)
            dist_alpha = sum(d.alpha_torque for d in disturbances if d.start <= t < d.end)
            dist_theta = sum(d.theta_torque for d in disturbances if d.start <= t < d.end)
            # Motor realization of the arm-acceleration command.
            tau_cmd = torque_for_arm_acceleration(x[1], x[2], x[3], u_cmd, params)
            if voltage_limit:
                voltage = (actuator.phase_resistance * tau_cmd / actuator.kt
                           + actuator.kt * x[2])
                voltage = float(np.clip(voltage, -actuator.max_voltage, actuator.max_voltage))
                tau = actuator.kt * (voltage - actuator.kt * x[2]) / actuator.phase_resistance
            else:
                tau, voltage = tau_cmd, np.nan
            tau += dist_theta
            x = rk4_step_tau(x, tau, dist_alpha, step, params)
            t += step
        times.append(t_next)
        states.append(x.copy())
        commands.append(u_cmd)
        torques.append(tau)
        voltages.append(voltage)

    x_arr = np.array(states)
    return Trace(
        t=np.array(times),
        x=x_arr,
        u=np.array(commands),
        tau=np.array(torques),
        voltage=np.array(voltages),
        energy=np.array([pendulum_energy(xi[1], xi[3], params) for xi in x_arr]),
        up_err=np.array([upright_error(xi[1]) for xi in x_arr]),
    )
