"""NLPMC: unified energy swing-up + LQR balancing NMPC for the Furuta pendulum.

The controller is a single nonlinear predictive law,

    u(x) = u_nom(x) + du*,      du* = argmin of the OCP below,

where ``u_nom`` is the *smooth* unification of the two existing controllers:
an energy-pumping term that dominates far from the upright and the LQR that
takes over near it (no phase machine, one continuous nonlinear law).  The
NMPC optimizes a bounded correction ``du`` around it over the nonlinear
prediction model, so the controller anticipates dynamics, respects actuator
limits and rejects disturbances while the nominal law keeps the system in a
good region.

Per sample the OCP solved with acados (SQP-RTI) is

    min  sum_k  l(x_k, du_k) + m(x_N)
    s.t. x_{k+1} = f(x_k, u_nom(x_k) + du_k)     (RK4, zero-order hold)
         |u_nom(x_k) + du_k| <= u_max            (arm acceleration)
         |tau(x_k, u_k)|     <= tau_max          (optional actuator torque)
         |du_k| <= du_max

with the stage cost matching the LQR weights Q = diag(1, 100, 1, 1), R = 0.1
of ``furuta/include/furuta/lqr.hpp``,

    l = 0.5 * ( wU * (2 sin((a-pi)/2))^2 + wT * theta^2
              + wTd * theta_dot^2 + wAd * alpha_dot^2 + wD * du^2 )

and the terminal cost from the LQR Riccati solution at the upright
equilibrium (quasi-infinite-horizon NMPC, Chen & Allgöwer 1998):

    m(x) = 0.5 * e^T P e,   e = [theta, 2 sin((a-pi)/2), theta_dot, alpha_dot].

The upright error ``2 sin((a-pi)/2)`` equals ``a - pi`` near the top and is
bounded on the circle, so the terminal cost has no branch cut and no spurious
minimum at the hanging equilibrium.
"""

from __future__ import annotations

import hashlib
import time
from dataclasses import dataclass
from pathlib import Path

import casadi as ca
import numpy as np
from scipy.linalg import solve_continuous_are

from .model import linearize_upright, pendulum_energy, rk4_step
from .params import DEFAULT_ACTUATOR, DEFAULT_PARAMS, ActuatorParams, FurutaParams


@dataclass(frozen=True)
class NlpmcWeights:
    """Least-squares weights of the NMPC correction cost.

    The quadratic part matches the existing LQR weights
    Q = diag(1, 100, 1, 1), R = 0.1 (``furuta/include/furuta/lqr.hpp``).
    The energy objective is embedded in the nominal law ``u_nom``.
    """

    upright: float = 100.0      # wU on (2 sin((a-pi)/2))^2
    theta: float = 50.0         # wT: arm centering (keeps the arm bounded)
    theta_dot: float = 0.1      # wTd
    alpha_dot: float = 0.1      # wAd
    correction: float = 5.0     # wD: correction effort
    terminal_scale: float = 1.0  # multiplies the LQR terminal cost


@dataclass(frozen=True)
class BlendGains:
    """Gains of the smooth energy/LQR nominal law (the unified controller)."""

    energy_gain: float = 500.0     # energy pump gain
    angle_band: float = 0.7        # |upright error| below which the LQR dominates
    angle_sharpness: float = 0.12
    energy_band: float = 0.3       # |E - E*| band for the LQR gate
    energy_sharpness: float = 0.08
    theta_gain: float = 4.0        # arm centering in the swing-up phase
    theta_dot_gain: float = 1.0


@dataclass
class NlpmcDiagnostics:
    solve_times_ms: list
    statuses: list
    corrections: list


class NlpmcController:
    """Receding-horizon nonlinear controller (acados SQP-RTI)."""

    def __init__(self,
                 params: FurutaParams = DEFAULT_PARAMS,
                 actuator: ActuatorParams = DEFAULT_ACTUATOR,
                 weights: NlpmcWeights = NlpmcWeights(),
                 blend: BlendGains = BlendGains(),
                 dt: float = 0.02,
                 horizon: int = 50,
                 max_accel: float = 25.0,
                 max_correction: float = 5.0,
                 nlp_solver_type: str = "SQP_RTI",
                 qp_solver: str = "PARTIAL_CONDENSING_HPIPM",
                 nlp_solver_max_iter: int = 50,
                 qp_solver_iter_max: int = 100,
                 levenberg_marquardt: float = 0.0,
                 globalization: str = "FIXED_STEP",
                 build_root: Path | str = Path(__file__).resolve().parent.parent / "build",
                 verbose: bool = False) -> None:
        self.params = params
        self.actuator = actuator
        self.weights = weights
        self.blend = blend
        self.dt = float(dt)
        self.horizon = int(horizon)
        self.max_accel = float(max_accel)
        self.max_correction = float(max_correction)
        self.nlp_solver_type = nlp_solver_type
        self.qp_solver = qp_solver
        self.nlp_solver_max_iter = int(nlp_solver_max_iter)
        self.qp_solver_iter_max = int(qp_solver_iter_max)
        self.levenberg_marquardt = float(levenberg_marquardt)
        self.globalization = globalization
        self.diagnostics = NlpmcDiagnostics(solve_times_ms=[], statuses=[], corrections=[])

        # LQR gain / terminal cost from the linearization at the upright.
        _A, _B, _Q, _R = linearize_upright(params)
        P = solve_continuous_are(_A, _B, _Q, _R)
        self._P = P
        self._K = np.linalg.solve(_R, _B.T @ P)[0]

        tag = hashlib.sha1(repr((params, actuator, weights, blend, dt, horizon,
                                max_accel, max_correction,
                                nlp_solver_type, qp_solver,
                                nlp_solver_max_iter, qp_solver_iter_max,
                                levenberg_marquardt, globalization)).encode()).hexdigest()[:12]
        self.build_dir = Path(build_root) / f"nlpmc_{tag}"
        self._solver = self._build(self.build_dir, verbose)

    # ------------------------------------------------------------------ build
    def _upright_error(self, alpha: ca.SX) -> ca.SX:
        return 2.0 * ca.sin(0.5 * (alpha - np.pi))

    def _nominal_expr(self, x: ca.SX):
        """CasADi expression of the smooth (unclipped) energy/LQR blend."""
        p, b = self.params, self.blend
        theta, alpha, theta_dot, alpha_dot = x[0], x[1], x[2], x[3]
        upright = self._upright_error(alpha)
        energy = 0.5 * p.J2 * alpha_dot**2 + p.gravity_torque * (1.0 - ca.cos(alpha))
        energy_error = (energy - p.energy_star) / p.energy_star
        gate = (0.5 * (1.0 - ca.tanh((ca.fabs(upright) - b.angle_band) / b.angle_sharpness))
                * 0.5 * (1.0 - ca.tanh((ca.fabs(energy_error) - b.energy_band)
                                       / b.energy_sharpness)))
        u_lqr = -(self._K[0] * theta + self._K[1] * upright
                  + self._K[2] * theta_dot + self._K[3] * alpha_dot)
        u_energy = (-b.energy_gain * (p.energy_star - energy) * alpha_dot * ca.cos(alpha)
                    - b.theta_gain * theta - b.theta_dot_gain * theta_dot)
        return gate * u_lqr + (1.0 - gate) * u_energy, upright

    def _build(self, build_dir: Path, verbose: bool):
        from acados_template import AcadosModel, AcadosOcp, AcadosOcpSolver

        p, w = self.params, self.weights
        x = ca.SX.sym("x", 4)          # [theta, alpha, theta_dot, alpha_dot]
        du = ca.SX.sym("du", 1)        # correction on the arm acceleration
        theta, alpha, theta_dot, alpha_dot = x[0], x[1], x[2], x[3]

        u_nominal, upright = self._nominal_expr(x)
        # Smooth saturation keeps the applied input bounded by construction:
        # the model used by the NMPC is exactly the command sent to the plant.
        u_total = self.max_accel * ca.tanh((u_nominal + du) / self.max_accel)

        # Prediction model: nominal law + correction, passive pendulum hinge.
        m21 = p.coupling * ca.cos(alpha)
        h2 = -0.5 * p.J2 * ca.sin(2.0 * alpha) * theta_dot**2 + p.b2 * alpha_dot
        g2 = p.gravity_torque * ca.sin(alpha)
        alpha_ddot = -(m21 * u_total + h2 + g2) / p.J2
        xdot = ca.vertcat(theta_dot, alpha_dot, u_total, alpha_ddot)

        # Stage residuals (NONLINEAR_LS, W = I): 0.5 * sum r_i^2.
        residual = ca.vertcat(
            np.sqrt(w.upright) * upright,
            np.sqrt(w.theta) * theta,
            np.sqrt(w.theta_dot) * theta_dot,
            np.sqrt(w.alpha_dot) * alpha_dot,
            np.sqrt(w.correction) * du,
        )

        # Terminal LQR cost: 0.5 * (L^T e)^T (L^T e) = 0.5 e^T P e.
        L = np.linalg.cholesky(self._P)
        terminal = (np.sqrt(w.terminal_scale)
                    * ca.mtimes(L.T, ca.vertcat(theta, upright, theta_dot, alpha_dot)))

        model = AcadosModel()
        model.name = "furuta_nlpmc"
        model.x = x
        model.u = du
        model.f_expl_expr = xdot
        model.cost_y_expr = residual
        model.cost_y_expr_e = terminal

        ocp = AcadosOcp()
        ocp.model = model
        ocp.cost.cost_type = "NONLINEAR_LS"
        ocp.cost.W = np.eye(residual.rows())
        ocp.cost.yref = np.zeros((residual.rows(),))
        ocp.cost.cost_type_e = "NONLINEAR_LS"
        ocp.cost.W_e = np.eye(terminal.rows())
        ocp.cost.yref_e = np.zeros((terminal.rows(),))

        # Correction bounds; the total input is smoothly saturated above, so
        # no nonlinear constraint is needed.
        ocp.constraints.idxbu = np.array([0])
        ocp.constraints.lbu = np.array([-self.max_correction])
        ocp.constraints.ubu = np.array([+self.max_correction])
        # Fixed initial state; overwritten every sample (set(0, "lbx"/"ubx")).
        ocp.constraints.x0 = np.zeros(4)

        ocp.solver_options.N_horizon = self.horizon
        ocp.solver_options.tf = self.horizon * self.dt
        ocp.solver_options.integrator_type = "ERK"
        ocp.solver_options.sim_method_num_stages = 4
        ocp.solver_options.sim_method_num_steps = 1
        ocp.solver_options.nlp_solver_type = self.nlp_solver_type
        ocp.solver_options.hessian_approx = "GAUSS_NEWTON"
        ocp.solver_options.qp_solver = self.qp_solver
        ocp.solver_options.nlp_solver_max_iter = self.nlp_solver_max_iter
        ocp.solver_options.qp_solver_iter_max = self.qp_solver_iter_max
        ocp.solver_options.levenberg_marquardt = self.levenberg_marquardt
        ocp.solver_options.globalization = self.globalization
        ocp.solver_options.print_level = 1 if verbose else 0

        build_dir.mkdir(parents=True, exist_ok=True)
        ocp.code_gen_options.code_export_directory = str(build_dir / "c_generated_code")
        ocp.code_gen_options.json_file = str(build_dir / "acados_ocp.json")
        return AcadosOcpSolver(ocp, generate=True, build=True)

    # ------------------------------------------------------------------- solve
    def _nominal_raw(self, state) -> float:
        """Smooth energy/LQR blend (the unified nonlinear law), unclipped."""
        x = np.asarray(state, dtype=float)
        p, b = self.params, self.blend
        up = 2.0 * np.sin(0.5 * (x[1] - np.pi))
        energy = pendulum_energy(x[1], x[3], p)
        energy_error = (energy - p.energy_star) / p.energy_star
        gate = (0.5 * (1.0 - np.tanh((abs(up) - b.angle_band) / b.angle_sharpness))
                * 0.5 * (1.0 - np.tanh((abs(energy_error) - b.energy_band)
                                       / b.energy_sharpness)))
        u_lqr = -float(self._K @ np.array([x[0], up, x[2], x[3]]))
        u_energy = (-b.energy_gain * (p.energy_star - energy) * x[3] * np.cos(x[1])
                    - b.theta_gain * x[0] - b.theta_dot_gain * x[2])
        return float(gate * u_lqr + (1.0 - gate) * u_energy)

    def _saturate(self, u: float) -> float:
        return float(self.max_accel * np.tanh(u / self.max_accel))

    def nominal_command(self, state) -> float:
        """Smooth energy/LQR blend with the same saturation as the model."""
        return self._saturate(self._nominal_raw(state))

    def reset(self, x0=None) -> None:
        """Reset the QP warm start and seed the horizon with the nominal law."""
        self._solver.reset()
        if x0 is not None:
            self._seed_horizon(np.asarray(x0, dtype=float))

    def _seed_horizon(self, x0: np.ndarray) -> None:
        """Dynamically consistent initial guess from the nominal blend law.

        The correction is seeded to zero, so the linearization point is the
        (working) nominal trajectory rather than the hanging state.
        """
        x = np.asarray(x0, dtype=float).copy()
        for stage in range(self.horizon):
            u = self.nominal_command(x)
            self._solver.set(stage, "x", x)
            self._solver.set(stage, "u", np.zeros(1))
            x = rk4_step(x, u, self.dt, self.params)
        self._solver.set(self.horizon, "x", x)
        self._pin_initial_state(x0)

    def _pin_initial_state(self, state) -> None:
        """Fix x(0) at runtime (updating the bounds, not just the guess)."""
        state = np.asarray(state, dtype=float)
        self._solver.set(0, "lbx", state)
        self._solver.set(0, "ubx", state)

    def command(self, state) -> float:
        """Solve the OCP for ``state`` and return the arm acceleration."""
        u_nominal_raw = self._nominal_raw(state)
        t0 = time.perf_counter()
        self._pin_initial_state(state)
        status = self._solver.solve()
        self.diagnostics.solve_times_ms.append(1e3 * (time.perf_counter() - t0))
        self.diagnostics.statuses.append(status)
        if status not in (0, 2):
            # Safety fallback: the nominal law always keeps the pendulum stable.
            self.diagnostics.corrections.append(0.0)
            return self._saturate(u_nominal_raw)
        du = float(np.clip(self._solver.get(0, "u")[0],
                           -self.max_correction, self.max_correction))
        self.diagnostics.corrections.append(du)
        return self._saturate(u_nominal_raw + du)

    def predict(self):
        """Return the current predicted (x, u) horizon, for diagnostics/plots."""
        xs = np.array([self._solver.get(i, "x") for i in range(self.horizon + 1)])
        us = np.array([self._solver.get(i, "u") for i in range(self.horizon)])
        return xs, us
