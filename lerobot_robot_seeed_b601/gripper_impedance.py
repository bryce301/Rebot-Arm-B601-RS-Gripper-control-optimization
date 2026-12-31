"""B601-RS gripper impedance, following LeRobot v0.7.1 (radians, seconds, Nm)."""

import logging
import math
import time

from .seeed_b601_rs_follower import SeeedB601RSFollower

logger = logging.getLogger(__name__)


class GripperImpedance:
    damping = 1.5

    def __init__(self):
        self.previous = None
        self.target_velocity = 0.0
        self.limit = 1.0
        self.torque = 0.0

    def update(self, target, position, velocity, now):
        if not all(math.isfinite(v) for v in (target, position, velocity, now)):
            raise ValueError("Invalid gripper target or feedback")
        measured = 0.0
        if self.previous is not None:
            last_time, last_target, last_position = self.previous
            dt = now - last_time
            desired = (target - last_target) / dt if dt > 0 else 0.0
            filtered = 0.3 * desired + 0.7 * self.target_velocity
            self.target_velocity = max(-3.0, min(3.0, filtered))
            measured = (position - last_position) / dt if dt > 0 else 0.0
        self.previous = now, target, position
        self.limit = 3.5 if abs(measured) > 0.25 else 1.0
        torque = 12.0 * (target - position) + 0.05 * (self.target_velocity - velocity)
        self.torque = max(-self.limit, min(self.limit, torque))
        return self.torque


class RSImpedanceFollower(SeeedB601RSFollower):
    """Shared RS impedance controller for teleoperation and policy deployment."""

    def __init__(self, config):
        config.gripper_control_mode = "torque"
        config.gripper_max_step_deg = 0.0
        config.joint_limits["gripper"] = (0.0, 270.0)
        super().__init__(config)
        self.impedance = GripperImpedance()

    def _configure_before_enable(self):
        super()._configure_before_enable()
        self._active_gripper_torque_limit_nm = self.motors["gripper"].robstride_get_param_f32(0x700B, 1000)
        logger.info("Gripper 0x700B readback: %.3f Nm", self.active_gripper_torque_limit_nm)

    def mit_output_torque_limit(self, motor, pos_target):
        state = self.get_motor_states()["gripper"]
        self.gripper_feedback = state
        return self.impedance.update(pos_target, state.pos, state.vel, time.monotonic())

    def get_motor_states(self):
        try:
            states = super().get_motor_states()
            if any(states.get(name) is None for name in self.motor_names):
                raise RuntimeError("Missing RS feedback")
            return states
        except Exception:
            self._emergency_disable_requested = True
            try:
                self.motors["gripper"].send_mit(0.0, 0.0, 0.0, GripperImpedance.damping, 0.0)
            finally:
                self.bus.disable_all()
            raise
