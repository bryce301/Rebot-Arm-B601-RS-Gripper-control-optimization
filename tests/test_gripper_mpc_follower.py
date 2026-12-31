"""Offline check of the MPC gripper path with mocked motors. Never opens a bus."""

import csv
import io
import time
from types import SimpleNamespace
from unittest.mock import Mock

import pytest
from lerobot_robot_seeed_b601.config_seeed_b601_rs_follower import SeeedB601RSFollowerConfig
from lerobot_robot_seeed_b601.seeed_b601_rs_follower import SeeedB601RSFollower

import teleop
from lerobot_robot_seeed_b601.gripper_mpc_follower import CAN_TIMEOUT, TORQUE_LIMIT, MPCGripperFollower


@pytest.fixture
def robot(monkeypatch, tmp_path):
    config = SeeedB601RSFollowerConfig(port="none", id="test", calibration_dir=tmp_path)
    robot = MPCGripperFollower(config)
    robot.bus = Mock()
    robot.motors = {name: Mock() for name in robot.motor_names}
    registers = {}
    gripper = robot.motors["gripper"]
    gripper.robstride_write_param_f32.side_effect = registers.__setitem__
    gripper.robstride_write_param_u32.side_effect = registers.__setitem__
    gripper.robstride_get_param_f32.side_effect = lambda key, _: registers[key]
    gripper.robstride_get_param_u32.side_effect = lambda key, _: registers[key]
    robot.registers = registers

    def states(self):
        return {
            name: SimpleNamespace(
                pos=1.0, vel=0.0, torq=0.0, t_mos=30.0, status_code=0, sequence=1, source="test",
                arbitration_id=0x028007FD, received_monotonic_s=time.monotonic(),
            )
            for name in self.motor_names
        }

    monkeypatch.setattr(SeeedB601RSFollower, "get_motor_states", states)
    monkeypatch.setattr(SeeedB601RSFollower, "_configure_before_enable", lambda self: None)
    return robot


def test_registers_are_set_and_timeout_cleared(robot):
    robot._configure_before_enable()
    assert robot.registers[TORQUE_LIMIT] == pytest.approx(3.1)
    assert robot.registers[CAN_TIMEOUT] == 5000
    robot._configure_before_disconnect()
    assert robot.registers[CAN_TIMEOUT] == 0


def test_every_log_field_is_written(robot):
    robot._configure_before_enable()
    text = io.StringIO()
    writer = csv.DictWriter(text, teleop.CSV_FIELDS)
    writer.writeheader()
    logger = teleop.TeleopCsvLogger(robot, writer, text)
    action = {f"{name}.pos": 0.0 for name in robot.motor_names} | {"gripper.pos": 40.0}
    for _ in range(3):
        logger.send_and_log(action, "teleop", 1.0)
    row = list(csv.DictReader(io.StringIO(text.getvalue())))[-1]
    assert row["mpc_mode"] == "mpc"
    # The contact columns are filled only while an object is held.
    empty = {key for key in teleop.CSV_FIELDS if row[key] == ""}
    assert empty == {"mpc_contact_deg", "mpc_contact_by"}
    # Leader 40 deg maps to 240 deg. The motor adds no damping of its own.
    assert robot.motors["gripper"].send_mit.call_args.args == (0, 0, 0, 0.0, float(row["tau_ff_nm"]))
    assert float(row["tau_ff_nm"]) == pytest.approx(3.0)


def test_gripper_is_kept_alive_while_homing(robot):
    robot._in_safe_zero = True
    robot.send_action({"wrist_roll.pos": 0.0})
    robot.motors["gripper"].send_mit.assert_called_once_with(0.0, 0.0, 0.0, 1.5, 0.0)
