"""The identification recovers a known model from simulated trials."""

import csv

import identify
import numpy as np
import pytest

from rs00_gripper_mpc.model import GripperModel

TRUE = GripperModel(0.03, 0.04, 0.05, 0.08, static=0.4)


def test_recovers_known_parameters(tmp_path):
    path = tmp_path / "trials.csv"
    with path.open("w", newline="") as file:
        writer = csv.writer(file)
        writer.writerow(["trial", "kind", "t_s", "position_rad", "velocity_rad_s", "torque_nm"])
        for sign in (1, -1):
            plans = [("motion", [level] * 15 + [0.0] * 6 + [-0.6] * 6) for level in (0.6, 1.0, 1.4)]
            plans.append(("ramp", list(np.linspace(0.2, 0.6, 60))))
            for index, (kind, torques) in enumerate(plans):
                q, v = 2.0, 0.0
                for tick, u in enumerate([*torques, 0.0]):
                    writer.writerow([f"{index}{sign}", kind, tick * 0.005, q, v, sign * u])
                    q, v = TRUE.step(q, v, sign * u, 0.005)
    data = identify.load(path)
    model = identify.fit_static(identify.fit_motion(data["motion"]), data["ramp"])
    assert model.inertia == pytest.approx(TRUE.inertia, rel=0.02)
    assert model.viscous == pytest.approx(TRUE.viscous, abs=0.005)
    assert model.coulomb_open == pytest.approx(TRUE.coulomb_open, abs=0.01)
    assert model.coulomb_close == pytest.approx(TRUE.coulomb_close, abs=0.01)
    assert model.static == pytest.approx(TRUE.static, abs=0.02)
