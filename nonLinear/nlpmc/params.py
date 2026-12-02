"""Furuta pendulum model parameters.

Mirror of ``furuta/include/furuta/parameters.hpp`` so that the NMPC and the
existing C++ controller describe the same plant.  All values are CAD/motor
data; friction coefficients are the (not yet identified) values currently in
the repository.
"""

from dataclasses import dataclass
from math import pi


@dataclass(frozen=True)
class FurutaParams:
    """Rigid-body and dissipation parameters (README §3.3).

    Friction note: ``furuta/include/furuta/parameters.hpp`` currently carries
    ``b1 = b2 = 0.0010`` as unidentified placeholders.  With ``b2 = 0.0010``
    the hinge dissipation exceeds the maximum swing-up pump power allowed by
    the firmware voltage cap, so no controller can swing up (see README §7.5).
    The defaults here are the values used by the repo's own nonlinear tests
    (``furuta/tests/lqr_test.cpp``): ``b1 = 0.0006``, ``b2 = 2e-5``.
    """

    m1: float = 0.096567        # pinwheel (arm) mass [kg]
    l1: float = 0.0070202       # motor axis -> arm CoM [m]
    L1: float = 0.079073        # motor axis -> pendulum hinge [m]
    J1: float = 8.3141106e-05   # arm inertia about its CoM [kg m^2]
    m2: float = 0.021332        # pendulum mass [kg]
    l2: float = 0.066611        # hinge -> pendulum CoM [m]
    L2: float = 0.0859          # hinge -> tip [m]
    J2: float = 1.0513e-04      # pendulum inertia about the hinge (hat J2) [kg m^2]
    b1: float = 0.0006          # arm viscous friction [N m s/rad]
    b2: float = 2.0e-5          # pendulum viscous friction [N m s/rad]
    g: float = 9.81             # gravity [m/s^2]

    @property
    def J0(self) -> float:
        """Total inertia seen by the motor with the pendulum down (hat J0)."""
        return self.J1 + self.m1 * self.l1**2 + self.m2 * self.L1**2

    @property
    def coupling(self) -> float:
        """Inertial coupling m2*L1*l2."""
        return self.m2 * self.L1 * self.l2

    @property
    def gravity_torque(self) -> float:
        """Pendulum gravity torque coefficient m2*g*l2."""
        return self.m2 * self.g * self.l2

    @property
    def energy_star(self) -> float:
        """Pendulum energy at the upright equilibrium E* = 2*m2*g*l2 [J]."""
        return 2.0 * self.gravity_torque


@dataclass(frozen=True)
class ActuatorParams:
    """Motor / actuation chain (README §8, ``motor.hpp``)."""

    max_rpm: float = 3850.0
    n_rpm: float = 3000.0
    n_power: float = 50.0
    phase_resistance: float = 1.38    # provisional, to be identified [ohm]
    mode: int = 0                     # Motor::kt formula selector
    max_voltage: float = 2.0          # firmware limit: model + PI <= 2 V (README §8)

    @property
    def kt(self) -> float:
        """Torque constant [N m/A] (``Motor::kt``, mode 0)."""
        rtrps = 2.0 * pi / 60.0
        if self.mode == 0:
            return (self.n_power / (self.n_rpm * rtrps)) / 3.30
        return 1.0 / (self.max_rpm / self.max_voltage * rtrps)


DEFAULT_PARAMS = FurutaParams()
DEFAULT_ACTUATOR = ActuatorParams()
