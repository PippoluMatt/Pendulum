"""NLPMC — nonlinear model predictive control for the Furuta pendulum.

One predictive controller that unifies energy-based swing-up and LQR
balancing (see ``docs/design.md``); the model mirrors
``furuta/include/furuta``.
"""

from .controller import BlendGains, NlpmcController, NlpmcWeights
from .model import (pendulum_energy, rk4_step, solve_acceleration,
                    torque_for_arm_acceleration, upright_error)
from .params import DEFAULT_ACTUATOR, DEFAULT_PARAMS, ActuatorParams, FurutaParams
from .simulate import Disturbance, Trace, simulate

__all__ = [
    "NlpmcController",
    "NlpmcWeights",
    "BlendGains",
    "FurutaParams",
    "ActuatorParams",
    "DEFAULT_PARAMS",
    "DEFAULT_ACTUATOR",
    "simulate",
    "Disturbance",
    "Trace",
    "pendulum_energy",
    "upright_error",
    "solve_acceleration",
    "torque_for_arm_acceleration",
    "rk4_step",
]
