# reBot Arm B601-RS 夹爪控制

[English](README.md) | **中文**

reBot Arm B601-RS 的 RS-00 夹爪力矩 MPC 控制器，附带 LeRobot 从臂驱动和遥操作脚本。空载时快速跟随主臂，夹到物体后只用很小的力矩保持。

## 为什么做这个

B601-RS 官方的夹爪控制是带力矩上限的弹簧阻尼控制。同一个上限既决定夹爪动得多快，也决定夹得多紧：上限小就慢、不跟手，上限大就夹得很重。本控制器把空载运动和夹持分开处理。

| | 官方控制方式 | 本控制器 |
|---|---|---|
| 我们的夹爪上测到的最高速度 | 228 °/s | 757 °/s |
| 运动时的力矩 | 最大 3.5 N·m | 最大 3.0 N·m |
| 夹住物体后的力矩 | 最大 1.0 N·m | 0.2 N·m |
| 到达目标前的刹车 | 没有规划 | 用电机模型提前规划 |

速度是在同一台机械臂上遥操作时测得的，测试时主臂动得比夹爪快。官方控制方式使用它的默认增益和力矩上限。

- **空载很跟手**：加速和刹车都能用满力矩，最快 750 °/s。
- **没有明显过冲**：目标停住后，42 次从 650–757 °/s 停下，夹爪最多越过目标 0.5°。这些目标都在行程两端附近。
- **夹持力矩小**：不需要力传感器，根据运动情况判断是否碰到物体。判定接触后，指令力矩在 30 毫秒内降到 1 N·m 以下，约 0.2–0.3 秒后稳定在 0.2 N·m。

## 工作原理

电机工作在 MIT 模式，KP = KD = 0，每个控制周期只发一个带正负号的前馈力矩：

1. **延迟补偿**：电机反馈有几毫秒的延迟。把这段时间里已经发出的力矩代入电机模型重新推算，得到当前的位置和速度。
2. **跟踪 MPC**：向前模拟 244 种力矩方案，每种 60 毫秒。会冲出行程或超过限速的方案直接排除，然后发送最优方案的第一个力矩。在台式机 CPU 上求解约 0.3 毫秒。
3. **接触检测**：满足任意一条就判定碰到了物体：实际速度明显低于模型预测（连续 4 个周期有 2.0 N·m 无法解释的阻力），或者用力推了 45 毫秒但没有动。
4. **夹持**：力矩变为朝向物体的 0.2 N·m，再加上抵抗运动的阻尼。主臂张开到超过接触位置 2° 时松开。

## 安装

需要支持 SocketCAN 的 Linux、Python 3.10+、LeRobot 和 MotorBridge 0.5+。已在 LeRobot 0.5.2、Python 3.12 上测试。

```bash
git clone https://github.com/bryce301/Rebot-Arm-B601-RS-Gripper-control-optimization.git
cd Rebot-Arm-B601-RS-Gripper-control-optimization
pip install -e .
pip install lerobot-teleoperator-rebot-arm-102
```

启动 CAN：

```bash
sudo ip link set can0 down 2>/dev/null
sudo ip link set can0 type can bitrate 1000000
sudo ip link set can0 up
```

## 运行

> 先清空工作范围，电源开关放在手边。夹爪动作很快。启动时整条机械臂会移动到主臂的姿态，退出时会回零。

```bash
python scripts/teleop.py --leader-port /dev/ttyUSB0 --robot-port can0
```

按 `Ctrl+C` 停止，CSV 日志保存在 `logs/`。加上 `--gripper-controller impedance` 可以和官方控制方式对比。

在自己的 LeRobot 代码里使用时，换掉从臂类即可：

```python
from lerobot_robot_seeed_b601 import SeeedB601RSFollowerConfig
from lerobot_robot_seeed_b601.gripper_mpc_follower import MPCGripperFollower

robot = MPCGripperFollower(SeeedB601RSFollowerConfig(port="can0", id="follower1"))
robot.connect()
robot.send_action(action)  # 以约 180 Hz 调用
```

夹爪电机超过 0.25 秒没收到指令会自动停下，避免程序卡死后一直出力。暂停发送动作时，需要持续调用 `robot.keep_alive()`。

## 参数

| 选项 | 默认值 | 含义 |
|---|---:|---|
| `--gripper-drive` | 3.0 N·m | 加速力矩 |
| `--gripper-brake` | 3.0 N·m | 刹车力矩 |
| `--gripper-planned-brake` | 2.0 N·m | 规划时假定的刹车力矩。越大刹得越晚，余量越小 |
| `--gripper-speed` | 750 °/s | 限速 |
| `--gripper-smooth` | 0.002 | 目标附近对力矩变化的惩罚。越大越平滑，但稍慢 |
| `--gripper-hold` | 0.2 N·m | 夹住物体后的力矩。设为负数则关闭接触检测 |
| `--gripper-hold-damping` | 0.32 N·m·s/rad | 夹持时的阻尼 |

电机模型在 [`rs00_gripper_mpc/model.py`](rs00_gripper_mpc/model.py)：

| 参数 | 值 |
|---|---:|
| 惯量 | 0.0221 kg·m² |
| 黏性摩擦 | 0.0261 N·m·s/rad |
| 库仑摩擦，张开 / 闭合 | 0.069 / 0.094 N·m |
| 起动所需力矩 | 0.54 N·m |

这些是从指令力矩到实际运动的等效参数，在一个夹爪上辨识得到。用在你的夹爪上时先从小力矩开始；如果手指或传动结构不同，需要重新辨识。

## 如何复现

### 1. 录制力矩数据

取走物体，用 KP = KD = 0 直接给电机发力矩。以约 200 Hz 记录每个控制周期的发送时间、指令力矩、位置和速度。张开和闭合两个方向都要录以下几类：

| 实验 | 用来辨识 |
|---|---|
| 几档力矩的短脉冲 | 惯量 |
| 加速到不同速度，直到你要用的最高速度 | 整个速度范围内的摩擦 |
| 一次实验内改变力矩、零力矩滑行、反向刹车 | 摩擦和刹车特性 |
| 在不同位置从静止缓慢增加力矩 | 起动所需力矩 |

我们一共录了两批、355 条数据，力矩最大 3.0 N·m：

| 数据 | 力矩 | 条数 | 用途 |
|---|---|---:|---|
| 基础数据 | 最大 1.4 N·m | 175 | 辨识参数：91 条拟合、43 条验证、41 条测试 |
| 高力矩数据 | 0.9–3.0 N·m，包括加速和刹车 | 180 | 检验参数在控制器实际使用的 3.0 N·m 以内是否仍然准确 |

先用小力矩、短行程。每条实验结束时用电机自带的阻尼刹停，并在行程两端留足距离。

### 2. 辨识经典动力学模型

模型有五个参数：

```text
惯量 · dv/dt = 力矩 − 黏性系数 · v − 库仑摩擦
当 |力矩| < 起动力矩 且 |v| ≈ 0 时不动
```

拟合方法是从每条数据的起点向前模拟，让多步之后的位置和速度误差最小。不要直接对速度求导，噪声太大。把数据整理成一个 CSV（格式见脚本开头），然后运行：

```bash
pip install -e ".[identify]"
python scripts/identify.py train.csv --check test.csv
```

在我们的测试数据上，只给初始状态向前预测，平均位置误差为 20 毫秒后 0.11°、50 毫秒后 0.36°、100 毫秒后 0.82°。

这组参数在高力矩下同样适用。在 0.9–3.0 N·m 的 180 条数据上，实测速度变化与预测的平均偏差在 10% 以内。在其中 60 条测试数据上，平均位置误差为 20 毫秒后 0.13°、50 毫秒后 0.33°、100 毫秒后 0.75°，和低力矩时差不多。用两批数据一起重新拟合，这些误差的变化不到 0.05°，所以保留了原来的参数。

请同样检验到你打算使用的最大力矩。

### 3. 残差学习：试过，没有采用

我们训练过一个小网络（6→32→32→1），在经典模型上做最多 ±0.35 N·m 的修正。它对录制数据的预测更准，但在仿真里用来控制夹爪，效果反而更差：

| | 经典模型 | 经典 + 残差 |
|---|---:|---:|
| 100 毫秒后的位置误差（测试数据） | 0.82° | 0.56° |
| 仿真运动的最终位置误差 | 0.19° | 0.65° |
| 多出 5 毫秒未知延迟时的最终位置误差 | 0.16° | 1.13° |
| 同样延迟下成功停到目标的次数 | 11 / 11 | 9 / 11 |

这组对比用的是较早的单次移动 MPC。本仓库的控制器只用经典模型，代码更简单，也只依赖 NumPy。

### 4. 搭建并调试控制器

1. 把辨识结果填进 `rs00_gripper_mpc/model.py` 的 `PARAMS`。
2. 空载，从小力矩、低速开始（例如 `--gripper-drive 1 --gripper-brake 1 --gripper-planned-brake 0.6 --gripper-speed 300`），逐步加大。
3. 逐步增大 `--gripper-planned-brake`，直到停得足够快；出现过冲就调小。
4. 跟随时力矩来回抖动，就增大 `--gripper-smooth`。
5. 空载快速开合，看日志里的 `mpc_blocking_nm`。接触阈值 `BLOCKED_NM` 必须高于它的峰值。
6. 最后再夹物体，调整 `--gripper-hold`。

## 局限

- 撞上物体的瞬间仍有短暂的力矩峰值，因为运动部件需要被停下来。控制器减小的是撞击之后的力矩。
- 夹爪全速运动时主臂突然反向，夹爪需要一段刹车距离，最多会越过折返点约 20°。
- 主臂对应的速度超过 750 °/s 时，夹爪会先落后，再追上。
- 物体较重或较滑时，0.2 N·m 可能不够。

## 仓库结构

| 路径 | 内容 |
|---|---|
| `rs00_gripper_mpc/` | 电机模型和控制器，只依赖 NumPy，不访问硬件 |
| `lerobot_robot_seeed_b601/` | LeRobot 从臂驱动，`gripper_mpc_follower.py` 负责接入控制器 |
| `scripts/teleop.py` | 用 reBot Arm 102 主臂遥操作 |
| `scripts/identify.py` | 参数辨识 |
| `tests/` | 离线测试：`pip install -e ".[identify,test]" && python -m pytest` |

## 来源

驱动基于 [Seeed-Projects/lerobot-robot-seeed-b601](https://github.com/Seeed-Projects/lerobot-robot-seeed-b601) 修改。MIT 许可证，见 [LICENSE](LICENSE)。
