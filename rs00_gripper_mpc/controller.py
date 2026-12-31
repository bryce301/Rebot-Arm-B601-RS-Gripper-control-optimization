"""Gripper controller: delay compensation, tracking MPC, contact detection and gentle hold.

SI units, no hardware access. Call update() once per control tick, then send the
returned torque as MIT feedforward with zero position, velocity, kp and kd.
"""

import math
import time
from collections import deque

from .model import PARAMS
from .tracking import BRAKE, DRIVE, HOLD_DAMPING, TrackingMPC, _interior

# Braking torque (Nm) assumed when deciding how early to slow down. Lower than BRAKE for margin.
PLANNED = 2.0
SMOOTH = 0.002  # cost on torque changes near the target
SPEED_DEG_S = 750

# Torque (Nm) kept on an object, applied as soon as contact is detected.
GRIP_NM = 0.2
# Torque per rad/s opposing the motion while holding. It brakes the gripper after an impact.
GRIP_DAMPING = HOLD_DAMPING
# Contact by model: mean torque opposing the motion over WINDOW ticks, from the difference
# between measured and predicted speed.
WINDOW, BLOCKED_NM = 4, 2.0
# Contact by stall: pushing towards the target without moving.
STALL_S, PUSH_NM, STILL = 0.045, 0.8, 0.25
MIN_ERROR = math.radians(3)  # closer to the target than this, the MPC rests by itself
RELEASE = math.radians(2)  # leader target this far on the opening side of the contact
FREE, SETTLE_S = 1.5, 0.1  # rad/s towards the target after settling: the object is gone


class GripperMPC:
    def __init__(
        self,
        *,
        drive=DRIVE,
        brake=BRAKE,
        planned=PLANNED,
        speed=SPEED_DEG_S,
        smooth=SMOOTH,
        grip=GRIP_NM,
        damping=GRIP_DAMPING,
        model=PARAMS,
        clock=time.monotonic,
    ):
        """grip is the torque held on an object. None disables contact detection."""
        if grip is not None and not 0 <= grip <= brake:
            raise ValueError("Grip torque must be within [0, brake]")
        if not 0 <= damping <= 2:
            raise ValueError("Grip damping must be within [0, 2] Nm s/rad")
        self.model = model
        self.mpc = TrackingMPC(
            self.model,
            drive=drive,
            brake=brake,
            planned=planned,
            speed_limit=math.radians(speed),
            smooth=smooth,
        )
        self.grip_nm, self.damping, self.clock = grip, damping, clock
        self.sent = deque([(-math.inf, 0.0)], maxlen=8)  # (time, torque), oldest first
        self.info = {}
        self.last = None  # previous feedback: position, velocity, time
        self.errors = deque(maxlen=WINDOW)  # (momentum error, dt, torque, earlier velocity)
        self.stalled = None  # feedback time at which the current stall began
        self.grip = 0  # direction of the hold, 0 while tracking
        self.contact = self.since = None
        self.by = ""

    def _now_state(self, q, v, received, now):
        """Replay the commands sent between the feedback and now."""
        sent = list(self.sent)
        for (start, u), (end, _) in zip(sent, sent[1:] + [(now, 0.0)]):
            dt = min(end, now) - max(start, received)
            if dt > 0:
                q, v = self.model.step(q, v, u, dt)
        return float(q), float(v)

    def _blocked(self, target, position, velocity, received):
        """Return why the gripper appears blocked on its way to the target, else ''."""
        error = _interior(target) - position
        toward = 1 if error > 0 else -1
        last, self.last = self.last, (position, velocity, received)
        if last is None or received <= last[2]:
            return ""
        expected = self._now_state(*last, received)[1]
        push = self.sent[-1][1]
        self.errors.append(
            (self.model.inertia * (velocity - expected), received - last[2], push, last[1])
        )
        far = abs(error) > MIN_ERROR
        if far and push * toward > PUSH_NM and abs(velocity) < STILL:
            if self.stalled is None:
                self.stalled = last[2]
        else:
            self.stalled = None
        e = self.errors
        blocking = -toward * sum(x[0] for x in e) / sum(x[1] for x in e)
        self.info.update(
            blocking_nm=blocking,
            stall_ms=0.0 if self.stalled is None else 1000 * (received - self.stalled),
        )
        if not far:
            return ""
        if self.stalled is not None and received - self.stalled >= STALL_S:
            return "stall"
        driven = sum(x[2] for x in e) / len(e) * toward > 0.6 or e[0][3] * toward > 0.3
        return "model" if len(e) == WINDOW and blocking > BLOCKED_NM and driven else ""

    def _release(self):
        self.grip, self.contact, self.stalled = 0, None, None
        self.errors.clear()
        self.mpc.held = None

    def update(self, target, position, velocity, received):
        tic = time.perf_counter()
        now = self.clock()
        if not all(math.isfinite(x) for x in (target, position, velocity, received)):
            raise ValueError("Invalid gripper target or feedback")
        q, v = self._now_state(position, velocity, received, now)
        self.info = {"blocking_nm": 0.0, "stall_ms": 0.0}
        reason = self._blocked(target, position, velocity, received)
        if self.grip:
            opened = self.grip * (target - self.contact) < -RELEASE
            reached = self.grip * (_interior(target) - position) <= 0
            gone = now - self.since > SETTLE_S and self.grip * velocity > FREE
            if opened or reached or gone:
                self._release()
        elif reason and self.grip_nm is not None:
            self.grip = 1 if _interior(target) > position else -1
            self.contact, self.since, self.by = position, now, reason
        if self.grip:
            step = self.mpc._trend(target)  # keeps the target history current
            limit = self.mpc.brake
            torque = max(-limit, min(limit, self.grip * self.grip_nm - self.damping * v))
            self.info.update(
                mode="grip",
                target_step_deg=math.degrees(step),
                contact_deg=math.degrees(self.contact),
                contact_by=self.by,
            )
        else:
            torque = self.mpc.command(q, v, self.sent[-1][1], target)
            self.info.update(self.mpc.info)
        self.info.update(
            planned_nm=self.mpc.planned,
            smooth=self.mpc.smooth,
            grip_damping=self.damping,
            speed_limit_deg_s=math.degrees(self.mpc.speed_limit),
            state_deg=math.degrees(q),
            state_deg_s=math.degrees(v),
            feedback_delay_ms=1000 * (now - received),
            solve_ms=1000 * (time.perf_counter() - tic),
        )
        self.sent.append((self.clock(), torque))
        return torque
