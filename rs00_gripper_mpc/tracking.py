"""Position tracking by sampling torque plans. SI units, no hardware access."""

from collections import deque
from math import radians

import numpy as np

from .model import GripperModel

DT = 0.005  # s, prediction step
TRAVEL = radians(270)
MARGIN = radians(1.5)
DRIVE, BRAKE = 3.0, 3.0
HORIZON = 12
SMOOTH_ERROR = radians(3)
# Following matters more than exact rest position, so the hold band is deliberately wide.
HOLD_ENTER, HOLD_RELEASE = radians(0.8), radians(2)
HOLD_DAMPING = 0.32  # Nm s/rad


def _interior(angle):
    return min(TRAVEL - MARGIN, max(MARGIN, angle))


class TrackingMPC:
    """Choose the best torque plan over the next 60 ms and return its first torque."""

    def __init__(
        self,
        model: GripperModel,
        *,
        drive=DRIVE,
        brake=BRAKE,
        planned,
        speed_limit,
        smooth=0.0,
    ):
        """planned is the braking torque assumed when deciding how early to slow down.

        smooth adds a cost on torque changes while the position error is small.
        """
        if min(drive, brake) < 0 or planned <= 0:
            raise ValueError("Torque limits must be nonnegative, planned braking positive")
        self.model = model
        self.drive, self.brake = drive, brake
        self.planned = planned
        self.speed_limit = speed_limit
        self.smooth = smooth
        # Include the stronger side even when braking authority exceeds drive.
        peak = max(drive, brake)
        levels = np.linspace(-peak, peak, 2 * round(peak / 0.1) + 1)
        self.levels = np.tile(levels, 4)
        self.ticks = np.repeat([1, 3, 6, HORIZON], levels.size)
        self.history = deque(maxlen=5)
        self.held = None  # target at which the gripper came to rest
        self.info = {}  # what the last command was based on, for logging

    def _trend(self, target):
        # Extrapolate only when both halves of the past 20 ms agree in direction.
        h = self.history
        h.append(target)
        if len(h) < 5 or (target - h[2]) * (h[2] - h[0]) <= 0:
            return 0.0
        return (target - h[0]) / 4

    def command(self, q, v, previous, target):
        """Return one signed torque. previous is the torque sent last."""
        delta = self._trend(target)
        damping = float(np.clip(-HOLD_DAMPING * v, -self.brake, self.brake))
        self.info = {"mode": "hold", "target_step_deg": np.degrees(delta)}
        # Near the target, fighting static friction would cause a sustained oscillation. Only damp
        # until the error is larger or the target moves.
        error = abs(_interior(target) - _interior(q))
        if self.held is not None:
            if error < HOLD_RELEASE and abs(target - self.held) < radians(0.3):
                return damping
            self.held = None
        if abs(v) < 0.35 and error < HOLD_ENTER and abs(delta) < radians(0.05):
            self.held = target
            return damping

        # If starting inside a margin, allow only holding or retreating from that end.
        low, high = min(MARGIN, q), max(TRAVEL - MARGIN, q)
        x, w = q, v
        inertia = self.model.inertia
        cost = np.zeros_like(self.levels)
        # Weight on torque changes. Far from the target it stays small, to keep fast moves fast.
        change = 0.00004 + self.smooth * np.exp(-(((target - q) / SMOOTH_ERROR) ** 2))
        for k in range(HORIZON):
            brake = np.clip(-w * inertia / DT, -self.brake, self.brake)
            u = np.where(k < self.ticks, self.levels, brake)
            if self.drive != self.brake:
                # Reclassify after each predicted reversal. At rest only drive applies.
                bound = np.where(u * w < 0, self.brake, self.drive)
                u = np.clip(u, -bound, bound)
            if k == 0:
                first = u
            x, w = self.model.step(x, w, u, DT)
            if k == 0:
                x1, w1 = x, w
            # Reject any path lacking room for one more tick and a frictionless stop.
            stop = x + w * (DT + abs(w) * inertia / (2 * self.planned))
            cost[(stop < low) | (stop > high) | (x < low) | (x > high)] = np.inf
            cost[abs(w) > self.speed_limit] = np.inf
            ref = _interior(target + (k + 1) * delta)
            cost += (ref - x) ** 2 + change * (u - previous) ** 2
            previous = u

        # Integrate dv/dt = -(c + b*v)/inertia for the nominal stopping point.
        c = self.planned + np.where(w > 0, self.model.coulomb_open, self.model.coulomb_close)
        b = self.model.viscous
        dist = (
            inertia / b * (abs(w) - c / b * np.log1p(b * abs(w) / c))
            if b
            else inertia * w**2 / (2 * c)
        )
        cost += 5 * (ref - x - np.sign(w) * dist) ** 2
        if not delta:
            # A stationary target warrants early braking, even far from either end.
            miss = (x - ref) * np.sign(w) + inertia * w**2 / (2 * self.planned)
            cost += 160 * np.maximum(0, miss) ** 2
        i = np.argmin(cost)
        self.info.update(
            mode="mpc",
            feasible=int(np.isfinite(cost).sum()),
            cost=float(cost[i]),
            plan_nm=float(self.levels[i]),
            plan_ticks=int(self.ticks[i]),
            next_deg=np.degrees(x1[i]),
            next_deg_s=np.degrees(w1[i]),
            end_deg=np.degrees(x[i]),
            end_deg_s=np.degrees(w[i]),
            end_target_deg=np.degrees(ref),
        )
        if not np.isfinite(cost[i]):
            self.info["mode"] = "emergency_brake"
            # Already outside the predicted stopping envelope. Brake immediately.
            return float(np.clip(-v * inertia / DT, -self.brake, self.brake))
        return float(first[i])
