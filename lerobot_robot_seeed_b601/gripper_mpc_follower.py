"""B601-RS follower whose gripper is driven by the tracking MPC."""

import logging
import math
import time

from rs00_gripper_mpc.controller import (
    GRIP_DAMPING,
    GRIP_NM,
    PLANNED,
    SMOOTH,
    SPEED_DEG_S,
    GripperMPC,
)
from rs00_gripper_mpc.tracking import BRAKE, DRIVE

from .gripper_impedance import RSImpedanceFollower

logger = logging.getLogger(__name__)

TORQUE_LIMIT, CAN_TIMEOUT = 0x700B, 0x7028
TIMEOUT_TICKS = 5000  # 0.25 s. Without it, a hung program would leave the last torque applied.
RUNNING = 2

# Values from GripperMPC.info, logged as mpc_<name>.
_INFO = [
    "mode",  # mpc, hold (at rest), grip (holding an object), emergency_brake
    "solve_ms",
    "feedback_delay_ms",
    "state_deg",  # position and speed after compensating the feedback delay
    "state_deg_s",
    "target_step_deg",  # leader movement per tick used for extrapolation
    "planned_nm",  # braking torque assumed when deciding how early to slow down
    "speed_limit_deg_s",
    "smooth",
    "grip_damping",  # torque per rad/s opposing the motion while holding an object
    "feasible",  # candidate plans that satisfy all limits
    "cost",
    "plan_nm",
    "plan_ticks",
    "next_deg",  # predicted state after one tick
    "next_deg_s",
    "end_deg",  # predicted state and target after 60 ms
    "end_deg_s",
    "end_target_deg",
    "blocking_nm",  # torque opposing the motion, from measured minus predicted speed
    "stall_ms",  # time spent pushing towards the target without moving
    "contact_deg",  # where the object was met, while holding it
    "contact_by",  # model or stall
]
MPC_FIELDS = [f"mpc_{name}" for name in _INFO] + ["gripper_motor_mode", "gripper_received_s"]


class MPCGripperFollower(RSImpedanceFollower):
    gripper_motor_kd = 0.0

    def __init__(
        self,
        config,
        *,
        drive=DRIVE,
        brake=BRAKE,
        planned=PLANNED,
        speed=SPEED_DEG_S,
        smooth=SMOOTH,
        grip=GRIP_NM,
        damping=GRIP_DAMPING,
    ):
        if not (0 < drive <= 3 and 0 < brake <= 3 and 0 < planned <= brake):
            raise ValueError("Gripper torques must be within (0, 3] Nm, planned at most brake")
        if smooth < 0:
            raise ValueError("Gripper smoothing must be nonnegative")
        if not 0 < speed <= 800:
            raise ValueError("Gripper speed limit must be within (0, 800] deg/s")
        super().__init__(config)
        self.gripper_limit_nm = max(drive, brake) + 0.1
        self.controller = GripperMPC(
            drive=drive, brake=brake, planned=planned, speed=speed, smooth=smooth, grip=grip, damping=damping
        )
        self.mpc_log = {}
        self._warned = False

    def _configure_before_enable(self):
        gripper = self.motors["gripper"]
        gripper.robstride_write_param_f32(TORQUE_LIMIT, self.gripper_limit_nm)
        gripper.robstride_write_param_u32(CAN_TIMEOUT, TIMEOUT_TICKS)
        if gripper.robstride_get_param_u32(CAN_TIMEOUT, 1000) != TIMEOUT_TICKS:
            raise RuntimeError("Gripper communication timeout was not accepted")
        super()._configure_before_enable()
        if not math.isclose(self.active_gripper_torque_limit_nm, self.gripper_limit_nm, abs_tol=0.02):
            raise RuntimeError("Gripper torque limit was not accepted")
        # The first solve is slower than the rest.
        warm = GripperMPC()
        for _ in range(20):
            warm.update(2.0, 1.0, 0.0, time.monotonic())

    def keep_alive(self):
        """Send zero torque so the gripper motor does not time out while nothing else commands it."""
        self.motors["gripper"].send_mit(0.0, 0.0, 0.0, self.impedance.damping, 0.0)

    def _configure_after_enable(self):
        self.keep_alive()
        super()._configure_after_enable()
        self.keep_alive()

    def send_action(self, action, **kwargs):
        sent = super().send_action(action, **kwargs)
        if self._in_safe_zero and "gripper.pos" not in action:
            self.keep_alive()  # homing moves only the arm joints
        return sent

    def mit_output_torque_limit(self, motor, pos_target):
        state = self.get_motor_states()["gripper"]
        self.gripper_feedback = state
        torque = self.controller.update(
            pos_target, float(state.pos), float(state.vel), state.received_monotonic_s
        )
        mode = (state.arbitration_id >> 22) & 3
        if mode != RUNNING and not self._warned:
            self._warned = True
            logger.error("Gripper motor is not running (mode %d). Restart teleoperation.", mode)
        self.impedance.torque, self.impedance.limit = torque, self.controller.mpc.brake
        self.mpc_log = {
            f"mpc_{name}": self.controller.info.get(name, "") for name in _INFO
        } | {"gripper_motor_mode": mode, "gripper_received_s": state.received_monotonic_s}
        return torque

    def _configure_before_disconnect(self):
        super()._configure_before_disconnect()
        gripper = self.motors.get("gripper")
        if gripper is None:
            return
        try:
            gripper.disable()
            time.sleep(0.05)
            gripper.robstride_write_param_u32(CAN_TIMEOUT, 0)
        except Exception:
            logger.warning("Could not clear the gripper communication timeout", exc_info=True)
