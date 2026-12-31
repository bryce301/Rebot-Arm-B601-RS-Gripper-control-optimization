#!/usr/bin/env python3
"""Identify the free-motion model of an RS-00 gripper from recorded torque trials.

Input: one CSV, one row per control tick, with the columns
  trial, kind, t_s, position_rad, velocity_rad_s, torque_nm
kind is "motion" (pulses, coasting, reverse braking) or "ramp" (slow torque ramps from rest).
torque_nm is the feedforward torque sent at t_s, with KP = KD = 0. The state in the same row is the
feedback available when that torque was sent. The torque of the last row of a trial is ignored.
Use an unloaded gripper only, and keep some trials out of the file to check the result.
"""

import argparse
import csv
from collections import defaultdict
from dataclasses import replace

import numpy as np
from scipy.optimize import least_squares

from rs00_gripper_mpc.model import GripperModel

POSITION_SCALE, VELOCITY_SCALE = 0.02, 0.4  # rad and rad/s that count as an equally large error
CHECK_TICKS = (4, 10, 20, 50)  # prediction lengths compared with the measurement


def load(path):
    trials = defaultdict(list)
    with open(path, newline="") as file:
        for row in csv.DictReader(file):
            values = [float(row[k]) for k in ("t_s", "position_rad", "velocity_rad_s", "torque_nm")]
            trials[row["kind"], row["trial"]].append(values)
    groups = {"motion": [], "ramp": []}
    for (kind, name), rows in trials.items():
        t, q, v, u = np.array(rows).T
        if len(t) < 2 or np.any(np.diff(t) <= 0):
            raise ValueError(f"Trial {name} needs increasing time stamps")
        groups[kind].append((t, q, v, u[:-1]))
    return groups


def fit_motion(trials):
    """Fit inertia and friction to predictions that start at every fourth tick."""
    starts = [(trial, i) for trial in trials for i in range(0, len(trial[3]), 4)]
    n = max(len(trial[3]) for trial in trials)

    def stack(field):
        size = n + (field < 3)
        parts = [trial[field][i:] for trial, i in starts]
        return np.array([np.pad(p, (0, size - len(p)), mode="edge") for p in parts]).T

    t, q, v, u = map(stack, range(4))
    dt = np.diff(t, axis=0)
    length = (dt > 0).sum(axis=0)
    used = (dt > 0) & np.isin(np.arange(1, n + 1)[:, None], CHECK_TICKS)
    used[length - 1, np.arange(len(length))] = True
    dt[dt == 0] = 0.005

    def errors(params):
        model = GripperModel(*params)
        x, w = q[0], v[0]
        result = []
        for i, h in enumerate(dt):
            x, w = model.step(x, w, u[i], h)
            result.append([(x - q[i + 1]) / POSITION_SCALE, (w - v[i + 1]) / VELOCITY_SCALE])
        return np.array(result).transpose(0, 2, 1)[used].ravel()

    fit = least_squares(
        errors,
        [0.02, 0.03, 0.16, 0.16],
        bounds=([0.001, 0, 0, 0], [0.1, 0.3, 0.7, 0.7]),
        loss="soft_l1",
        x_scale="jac",
    )
    if not fit.success:
        raise RuntimeError(fit.message)
    return GripperModel(*map(float, fit.x))


def fit_static(model, trials):
    """Choose the starting torque that best reproduces where the ramps end."""

    def error(static):
        candidate = replace(model, static=float(static))
        total = 0.0
        for t, q, v, u in trials:
            x, w = q[0], v[0]
            for torque, h in zip(u, np.diff(t)):
                x, w = candidate.step(x, w, torque, h)
            total += abs(x - q[-1]) / POSITION_SCALE + abs(w - v[-1]) / VELOCITY_SCALE
        return total

    return replace(model, static=float(min(np.arange(0.2, 0.8, 0.005), key=error)))


def report(model, trials):
    """Print the open-loop position error after fixed prediction lengths."""
    for ticks in CHECK_TICKS:
        errors = []
        for t, q, v, u in trials:
            dt = np.diff(t)
            for i in range(len(u) - ticks + 1):
                x, w = q[i], v[i]
                for k in range(i, i + ticks):
                    x, w = model.step(x, w, u[k], dt[k])
                errors.append(abs(np.degrees(x - q[i + ticks])))
        if errors:
            print(f"after {ticks:2d} ticks: mean {np.mean(errors):.2f} deg, worst {np.max(errors):.2f} deg")


def main():
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    parser.add_argument("csv")
    parser.add_argument("--check", help="CSV with trials that were not used for the fit")
    args = parser.parse_args()
    data = load(args.csv)
    if not data["motion"]:
        parser.error("no motion trials in the file")
    model = fit_motion(data["motion"])
    if data["ramp"]:
        model = fit_static(model, data["ramp"])
    print(model)
    checked = load(args.check) if args.check else data
    report(model, checked["motion"] + checked["ramp"])


if __name__ == "__main__":
    main()
