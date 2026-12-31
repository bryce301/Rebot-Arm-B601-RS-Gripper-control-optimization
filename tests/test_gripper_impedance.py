from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from lerobot_robot_seeed_b601.config_seeed_b601_rs_follower import SeeedB601RSFollowerConfig
from lerobot_robot_seeed_b601.gripper_impedance import GripperImpedance, RSImpedanceFollower
from lerobot_robot_seeed_b601.seeed_b601_rs_follower import SeeedB601RSFollower


def test_velocity_switch_and_reversal():
    control = GripperImpedance()
    assert control.update(4, 0, 0, 0) == 1
    assert control.update(4, 0.25, 0, 1) == 1
    assert control.update(4, 0.51, 0, 2) == 3.5
    assert control.update(0, 0.8, 0, 3) == -3.5
    assert control.update(0, 0.8, 0, 4) == -1


def test_filtered_velocity_and_pd():
    control = GripperImpedance()
    control.update(0, 0, 0, 0)
    assert control.update(0.1, 0.1, 1, 0.005) == pytest.approx(0.1)
    assert control.update(0.1, 0.09, 0, 0.015) == pytest.approx(0.12 + 0.05 * 2.1)


@pytest.fixture
def follower(tmp_path):
    robot = RSImpedanceFollower(SeeedB601RSFollowerConfig(port="none", id="test", calibration_dir=tmp_path))
    robot.bus = Mock()
    robot.motors = {name: Mock() for name in robot.motor_names}
    return robot


def test_real_motor_space_dispatch(follower):
    state = SimpleNamespace(pos=1.0, vel=0.0)
    follower.get_motor_states = lambda: {"gripper": state}
    action = {f"{name}.pos": 0.0 for name in follower.motor_names}
    motor = follower.motors["gripper"]
    for angle, torque in [(0, -1), (270, 1)]:
        action["gripper.pos"] = angle
        assert follower.send_motor_space_action(action, check_temperature=False) == action
        motor.send_mit.assert_called_with(0, 0, 0, 1.5, torque)
    assert motor.send_mit.call_count == 2


def test_feedback_loss_cuts_torque(follower, monkeypatch):
    monkeypatch.setattr(SeeedB601RSFollower, "get_motor_states", lambda self: {})
    with pytest.raises(RuntimeError, match="Missing RS feedback"):
        follower.get_motor_states()
    follower.motors["gripper"].send_mit.assert_called_once_with(0, 0, 0, 1.5, 0)
    follower.bus.disable_all.assert_called_once()
    assert follower._emergency_disable_requested


def test_startup_reads_but_does_not_write_template(follower):
    follower.config.use_active_report_state = False
    motor = follower.motors["gripper"]
    motor.robstride_get_param_f32.return_value = 14.0
    follower._configure_before_enable()
    motor.robstride_get_param_f32.assert_called_once_with(0x700B, 1000)
    motor.robstride_write_param_f32.assert_not_called()
