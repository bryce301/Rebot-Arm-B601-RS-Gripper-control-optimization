# reBot Arm B601-RS Gripper Control

**English** | [中文](README_zh.md)

A torque MPC for the RS-00 gripper of the reBot Arm B601-RS, packaged with the LeRobot follower driver and a teleoperation script. The gripper follows the leader quickly when it is empty and holds objects gently.

## Why

The stock B601-RS gripper controller is a spring-damper law with a torque limit. The same limit decides how fast the gripper moves and how hard it presses, so a low limit feels slow and a high limit grips hard. This controller treats free motion and holding separately.

| | Stock control law | This controller |
|---|---|---|
| Top speed on our gripper | 228 °/s | 757 °/s |
| Torque while moving | up to 3.5 Nm | up to 3.0 Nm |
| Torque while holding an object | up to 1.0 Nm | 0.2 Nm |
| Braking before the target | none planned | planned from a motor model |

Speeds were measured on one arm during teleoperation with the leader moving faster than the gripper. The stock law was run with its default gains and limits.

- **Fast when empty.** It uses the full torque to accelerate and to brake, up to 750 °/s.
- **No visible overshoot.** In 42 stops from 650–757 °/s onto a steady target, the gripper passed the target by at most 0.5°. All of these targets were near the ends of travel.
- **Gentle on objects.** Contact is detected from the motion, without a force sensor. The commanded torque drops below 1 Nm within 30 ms of detection and settles at 0.2 Nm in about 0.2–0.3 s.

## How it works

The motor runs in MIT mode with KP = KD = 0. Every control cycle sends one signed feedforward torque:

1. **Delay compensation.** Feedback is a few milliseconds old. The torques sent since then are replayed through the motor model to estimate the current position and speed.
2. **Tracking MPC.** 244 candidate torque plans are simulated 60 ms ahead. Plans that could not stop before the end of travel, or that exceed the speed limit, are rejected. The first torque of the best plan is sent. Solving takes about 0.3 ms on a desktop CPU.
3. **Contact detection.** The gripper has met an object if it is much slower than the model predicts (2.0 Nm of unexplained resistance over 4 cycles), or if it is pushed for 45 ms without moving.
4. **Hold.** The torque becomes 0.2 Nm towards the object plus damping against the motion. Opening the leader 2° past the contact point releases it.

## Install

Needs Linux with SocketCAN, Python 3.10+, LeRobot and MotorBridge 0.5+. Tested with LeRobot 0.5.2 and Python 3.12.

```bash
git clone https://github.com/bryce301/Rebot-Arm-B601-RS-Gripper-control-optimization.git
cd Rebot-Arm-B601-RS-Gripper-control-optimization
pip install -e .
pip install lerobot-teleoperator-rebot-arm-102
```

Bring up the CAN bus:

```bash
sudo ip link set can0 down 2>/dev/null
sudo ip link set can0 type can bitrate 1000000
sudo ip link set can0 up
```

## Run

> Clear the workspace and keep the power switch within reach. The gripper is fast. The whole arm moves to the leader pose at startup and returns to zero on exit.

```bash
python scripts/teleop.py --leader-port /dev/ttyUSB0 --robot-port can0
```

Press `Ctrl+C` to stop. A CSV log is written to `logs/`. Add `--gripper-controller impedance` to compare with the stock control law.

To use the controller in your own LeRobot code, replace the follower class:

```python
from lerobot_robot_seeed_b601 import SeeedB601RSFollowerConfig
from lerobot_robot_seeed_b601.gripper_mpc_follower import MPCGripperFollower

robot = MPCGripperFollower(SeeedB601RSFollowerConfig(port="can0", id="follower1"))
robot.connect()
robot.send_action(action)  # call at about 180 Hz
```

The gripper motor stops by itself after 0.25 s without a command, so a hung program cannot leave torque applied. Call `robot.keep_alive()` whenever you pause sending actions.

## Parameters

| Option | Default | Meaning |
|---|---:|---|
| `--gripper-drive` | 3.0 Nm | Accelerating torque |
| `--gripper-brake` | 3.0 Nm | Braking torque |
| `--gripper-planned-brake` | 2.0 Nm | Braking torque assumed when planning. Higher brakes later and leaves less margin |
| `--gripper-speed` | 750 °/s | Speed limit |
| `--gripper-smooth` | 0.002 | Cost on torque changes near the target. Higher is smoother and slightly slower |
| `--gripper-hold` | 0.2 Nm | Torque kept on an object. Negative disables contact detection |
| `--gripper-hold-damping` | 0.32 Nm·s/rad | Damping while holding |

Motor model, in [`rs00_gripper_mpc/model.py`](rs00_gripper_mpc/model.py):

| Parameter | Value |
|---|---:|
| Inertia | 0.0221 kg·m² |
| Viscous friction | 0.0261 Nm·s/rad |
| Coulomb friction, opening / closing | 0.069 / 0.094 Nm |
| Torque needed to start moving | 0.54 Nm |

These are effective values that relate the commanded torque to the motion. They were identified on one gripper. Start with low torque on yours, and identify it again if the fingers or the transmission differ.

## Reproduce it

### 1. Record torque trials

Remove any object and command the motor directly with KP = KD = 0. Log every control cycle at about 200 Hz: send time, commanded torque, position and speed. Use these trial types, in both directions:

| Trial | What it identifies |
|---|---|
| Short pulses at several torques | Inertia |
| Acceleration to different speeds, up to the highest you will use | Friction over the speed range |
| Changing torque within one trial, coasting at zero torque, reverse braking | Friction and braking behaviour |
| Slow torque ramps from rest at different positions | Torque needed to start moving |

We recorded two sets, 355 trials in total, with torques up to 3.0 Nm:

| Set | Torque | Trials | Used for |
|---|---|---:|---|
| Base | up to 1.4 Nm | 175 | Parameters: 91 for fitting, 43 for validation, 41 for testing |
| High torque | 0.9–3.0 Nm, driving and braking | 180 | Checking that the parameters hold up to the 3.0 Nm the controller uses |

Begin with low torque and short moves. Stop each trial with motor-side damping, and leave enough room before the ends of travel.

### 2. Identify the classical model

The model has five parameters:

```text
inertia · dv/dt = torque − viscous · v − Coulomb friction
no motion while |torque| < starting torque and |v| ≈ 0
```

Fit them by simulating each trial forward and minimising the position and speed errors over many steps. Differentiating the speed signal is too noisy. Put the trials in one CSV, using the format described at the top of the script:

```bash
pip install -e ".[identify]"
python scripts/identify.py train.csv --check test.csv
```

On our test trials, the mean open-loop position error was 0.11° after 20 ms, 0.36° after 50 ms and 0.82° after 100 ms.

The parameters also hold at high torque. In the 180 trials from 0.9 to 3.0 Nm, the measured speed change was on average within 10% of the prediction. On the 60 test trials of that set, the mean position error was 0.13° after 20 ms, 0.33° after 50 ms and 0.75° after 100 ms, about the same as at low torque. Fitting again with both sets changed these errors by less than 0.05°, so we kept the original parameters.

Do the same check up to the highest torque you plan to use.

### 3. Residual learning: tried, not used

We trained a small network (6→32→32→1) to correct the classical model by up to ±0.35 Nm. It predicted recorded motion better, but controlled the gripper worse in simulation:

| | Classical | Classical + residual |
|---|---:|---:|
| Position error after 100 ms, test trials | 0.82° | 0.56° |
| Final position error, simulated moves | 0.19° | 0.65° |
| Final position error with 5 ms of unmodelled delay | 0.16° | 1.13° |
| Simulated moves that settled on target, same delay | 11 of 11 | 9 of 11 |

This comparison used an earlier MPC for single moves. The controller here uses only the classical model, which also keeps it simple and dependent on NumPy alone.

### 4. Build and tune the controller

1. Put the identified values in `PARAMS` in `rs00_gripper_mpc/model.py`.
2. Without an object, start at low torque and speed (for example `--gripper-drive 1 --gripper-brake 1 --gripper-planned-brake 0.6 --gripper-speed 300`). Raise them step by step.
3. Raise `--gripper-planned-brake` until stops are quick, and lower it if the gripper overshoots.
4. Raise `--gripper-smooth` if the torque chatters while following.
5. Watch `mpc_blocking_nm` in the log during fast empty moves. The contact threshold `BLOCKED_NM` must stay above its peak.
6. Then grasp objects and adjust `--gripper-hold`.

## Limitations

- The impact itself still causes a short torque peak, because the moving parts must be stopped. The controller reduces what follows.
- If the leader reverses during a full-speed move, the gripper needs some distance to brake and can run up to about 20° past the turning point.
- At speeds above 750 °/s the leader outruns the gripper, and the gripper catches up.
- 0.2 Nm may be too little for heavy or slippery objects.

## Repository

| Path | Content |
|---|---|
| `rs00_gripper_mpc/` | Motor model and controller. NumPy only, no hardware access |
| `lerobot_robot_seeed_b601/` | LeRobot follower driver. `gripper_mpc_follower.py` connects the controller |
| `scripts/teleop.py` | Teleoperation with a reBot Arm 102 leader |
| `scripts/identify.py` | Parameter identification |
| `tests/` | Offline tests: `pip install -e ".[identify,test]" && python -m pytest` |

## Credits

The driver is based on [Seeed-Projects/lerobot-robot-seeed-b601](https://github.com/Seeed-Projects/lerobot-robot-seeed-b601). MIT license, see [LICENSE](LICENSE).
