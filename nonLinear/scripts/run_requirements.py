#!/usr/bin/env python3
"""NLPMC requirement verification.

Runs the unified controller on the nonlinear plant (RK4, voltage-limited
torque realization) and checks the three project requirements:

  1. swing-up from hanging to the upright in about 4 s;
  2. once upright, external impulses are counterbalanced;
  3. after a fall, the pendulum is brought back to the upright as fast as the
     actuator authority allows.

Plots are written to ``nonLinear/results/`` and the script exits non-zero if
any requirement fails.
"""

from __future__ import annotations

import os
import sys
from pathlib import Path

# Make the script runnable without the shell exports of DEPENDENCIES.md §4.
if os.environ.get("NLPMC_REEXEC") != "1":
    acados_dir = os.environ.get("ACADOS_SOURCE_DIR", os.path.expanduser("~/acados"))
    ld_path = os.environ.get("LD_LIBRARY_PATH", "")
    env = dict(os.environ)
    env["ACADOS_SOURCE_DIR"] = acados_dir
    env["LD_LIBRARY_PATH"] = os.pathsep.join(filter(None, [ld_path, os.path.join(acados_dir, "lib")]))
    env["NLPMC_REEXEC"] = "1"
    os.execvpe(sys.executable, [sys.executable, *sys.argv], env)

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

from nlpmc import NlpmcController, Disturbance, simulate  # noqa: E402

RESULTS = ROOT / "results"
FAILURES: list[str] = []


def check(name: str, ok: bool, detail: str) -> None:
    status = "PASS" if ok else "FAIL"
    print(f"  [{status}] {name}: {detail}")
    if not ok:
        FAILURES.append(name)


def failure_rate(controller: NlpmcController) -> float:
    statuses = np.array(controller.diagnostics.statuses)
    return float(np.mean(statuses == 4)) if statuses.size else 0.0


def plot_trace(trace, title: str, filename: str, corrections=None) -> None:
    t = trace.t
    fig, axes = plt.subplots(4, 2, figsize=(11, 9), sharex=True)
    axes[0, 0].plot(t, np.degrees(trace.x[:, 1]), color="tab:blue")
    axes[0, 0].axhline(180, ls="--", c="gray", lw=0.8)
    axes[0, 0].set_ylabel("alpha [deg]")
    axes[0, 1].plot(t, trace.x[:, 3], color="tab:blue")
    axes[0, 1].set_ylabel("alpha_dot [rad/s]")
    axes[1, 0].plot(t, trace.x[:, 0], color="tab:green")
    axes[1, 0].set_ylabel("theta [rad]")
    axes[1, 1].plot(t, trace.x[:, 2], color="tab:green")
    axes[1, 1].set_ylabel("theta_dot [rad/s]")
    axes[2, 0].plot(t, trace.energy, color="tab:red")
    axes[2, 0].axhline(2 * 0.021332 * 9.81 * 0.066611, ls="--", c="gray", lw=0.8,
                       label="E*")
    axes[2, 0].set_ylabel("E [J]")
    axes[2, 0].legend(loc="lower right", fontsize=8)
    axes[2, 1].plot(t, np.degrees(np.arctan2(np.sin(trace.x[:, 1] - np.pi),
                                             np.cos(trace.x[:, 1] - np.pi))),
                    color="tab:purple")
    axes[2, 1].set_ylabel("upright error [deg]")
    axes[3, 0].plot(t, trace.u, color="tab:orange", label="total u")
    if corrections is not None:
        axes[3, 0].plot(t, corrections[:len(t)], color="black", lw=0.8, label="NMPC du")
        axes[3, 0].legend(loc="upper right", fontsize=8)
    axes[3, 0].set_ylabel("arm acc [rad/s^2]")
    axes[3, 0].set_xlabel("t [s]")
    axes[3, 1].plot(t, trace.voltage, color="tab:brown")
    axes[3, 1].set_ylabel("V [V]")
    axes[3, 1].set_xlabel("t [s]")
    for ax in axes.ravel():
        ax.grid(alpha=0.3)
    fig.suptitle(title)
    fig.tight_layout()
    fig.savefig(RESULTS / filename, dpi=130)
    plt.close(fig)


def main() -> int:
    RESULTS.mkdir(parents=True, exist_ok=True)
    controller = NlpmcController()
    x_balance = np.array([0.0, np.pi, 0.0, 0.0])

    # 1. swing-up from hanging (the ~4 s requirement) ------------------------
    print("\n1) Swing-up from hanging")
    trace = simulate(controller, np.array([0.0, 0.01, 0.0, 0.0]), duration=14.0)
    capture, settle = trace.capture_time(), trace.settle_time()
    check("swing-up capture ~4 s", capture is not None and 2.5 <= capture <= 5.0,
          f"capture={capture:.2f} s (target ~4 s)")
    check("swing-up settles upright", settle is not None and settle <= 6.0,
          f"settle={settle:.2f} s")
    check("arm stays bounded", trace.max_abs(0) < 6.0, f"max|theta|={trace.max_abs(0):.2f} rad")
    check("no QP fallback", failure_rate(controller) < 0.01,
          f"fallback={failure_rate(controller):.1%}")
    plot_trace(trace, "NLPMC swing-up from hanging", "swingup_hanging.png",
               controller.diagnostics.corrections)

    # swing-up from a 20 deg push (faster, the repository test scenario)
    controller.reset()
    trace_push = simulate(controller, np.array([0.0, np.deg2rad(20.0), 0.0, 0.0]), duration=12.0)
    check("swing-up from 20 deg push", trace_push.capture_time() is not None
          and trace_push.capture_time() <= 4.0,
          f"capture={trace_push.capture_time():.2f} s")
    plot_trace(trace_push, "NLPMC swing-up from a 20 deg push", "swingup_push.png")

    # 2. impulse rejection while balancing -----------------------------------
    print("\n2) Impulse rejection while balancing")
    impulses = (Disturbance(3.0, 3.1, alpha_torque=0.001),
                Disturbance(5.0, 5.1, alpha_torque=-0.001))
    controller.reset()
    trace_imp = simulate(controller, x_balance, duration=8.0, disturbances=impulses)
    deviation = float(np.max(np.abs(trace_imp.up_err)))
    recoveries = [trace_imp.return_time(t + 0.1, angle_tol=0.05, speed_tol=1.5, hold=0.2)
                  for t in (3.0, 5.0)]
    check("impulses counterbalanced", all(r is not None and r <= 1.0 for r in recoveries),
          f"recovery={[f'{r:.2f} s' for r in recoveries]}")
    check("deviation stays small", deviation < 0.3, f"max|upright error|={deviation:.3f} rad")
    check("still upright at the end", abs(trace_imp.up_err[-1]) < 0.02,
          f"final={trace_imp.up_err[-1]:+.4f} rad")
    plot_trace(trace_imp, "NLPMC impulse rejection", "impulse_rejection.png")

    # 3. recovery after a fall ----------------------------------------------
    print("\n3) Recovery after a fall")
    # (a) pendulum released from the horizontal
    controller.reset()
    trace_fall = simulate(controller, np.array([0.0, np.pi / 2, 0.0, 0.0]), duration=10.0)
    check("recovery from horizontal", trace_fall.capture_time() is not None
          and trace_fall.capture_time() <= 3.0,
          f"capture={trace_fall.capture_time():.2f} s")
    plot_trace(trace_fall, "NLPMC recovery from the horizontal", "recovery_horizontal.png")

    # (b) a large hinge kick that knocks the balanced pendulum over
    controller.reset()
    trace_kick = simulate(controller, x_balance, duration=12.0,
                          disturbances=(Disturbance(2.0, 2.2, alpha_torque=0.02),))
    recovery = trace_kick.return_time(2.2)
    check("recovery after a fall", recovery is not None and recovery <= 3.0,
          f"recovery={recovery:.2f} s (kicked at t=2 s)")
    check("recovered upright at the end", abs(trace_kick.up_err[-1]) < 0.02,
          f"final={trace_kick.up_err[-1]:+.4f} rad")
    plot_trace(trace_kick, "NLPMC recovery after a large kick", "recovery_kick.png")

    # actuator / solver summary ----------------------------------------------
    print("\nActuator and solver")
    solve_ms = np.array(controller.diagnostics.solve_times_ms)
    print(f"  solve time: mean={solve_ms.mean():.2f} ms, max={solve_ms.max():.2f} ms")
    print(f"  correction: mean|du|={np.abs(controller.diagnostics.corrections).mean():.2f} rad/s^2")

    print(f"\nPlots written to {RESULTS}")
    if FAILURES:
        print(f"\nFAILED: {', '.join(FAILURES)}")
        return 1
    print("\nAll NLPMC requirements passed.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
