"""Free-motion model of the RS-00 gripper. SI units, opening is positive."""

from dataclasses import dataclass

import numpy as np

STILL = 0.25  # rad/s, below this the static threshold applies


@dataclass(frozen=True)
class GripperModel:
    """inertia * dv/dt = torque - viscous * v - Coulomb friction."""

    inertia: float  # kg m^2
    viscous: float  # Nm s/rad
    coulomb_open: float  # Nm
    coulomb_close: float  # Nm
    static: float = 0.0  # Nm, torque needed to start moving

    def step(self, q, v, u, dt):
        """Return position and velocity after holding torque u for dt. Accepts arrays."""
        # The implicit friction update stops at zero, so friction never reverses the motion.
        p = self.inertia * v + dt * u
        w = (
            np.maximum(p - dt * self.coulomb_open, 0) + np.minimum(p + dt * self.coulomb_close, 0)
        ) / (self.inertia + dt * self.viscous)
        w = np.where((abs(v) < STILL) & (abs(u) < self.static), 0.0, w)
        return q + dt * (v + w) / 2, w


# Identified on one unloaded B601-RS gripper with scripts/identify.py.
PARAMS = GripperModel(
    inertia=0.022093,
    viscous=0.026102,
    coulomb_open=0.068847,
    coulomb_close=0.094275,
    static=0.54,
)
