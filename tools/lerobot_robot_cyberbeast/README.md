# lerobot_robot_cyberbeast

把 **CyberBeast 关节模组**（`robot_mc` 固件，N32H473CE，CYBERBEAST CAN 协议）
接进 [LeRobot](https://github.com/huggingface/lerobot) 的机器人插件。

```bash
# 前置：robotmc>=0.2.0 必须先发布（本插件用它做 CAN 帧层）
pip install lerobot_robot_cyberbeast
pip install "lerobot_robot_cyberbeast[keyboard]"   # 键盘遥控需要 pynput

lerobot-teleoperate --robot.type=cyberbeast_arm \
                    --robot.interface=slcan --robot.channel=COM7 \
                    --robot.node_ids='{"joint1": 1}'
```

要求：Python ≥3.12、`lerobot>=0.7,<0.8`、`robotmc>=0.2.0`（`pip` 会自动装）。
从源码开发时用 `pip install -e .`；跑测试用 `pip install -e ".[test,keyboard]"`。

## 它是什么 / 不是什么

- **是**：一个 `Robot` + `MotorsBusBase` 的实现，`*.pos` 用 **rad（输出轴）**，
  底层用固件的 CSP/MIT 控制帧，单帧往返带回位置/速度/电流/温度/错误。
- **不是**：不是 `SerialMotorsBus` 的舵机模型。零位、软限位、减速比、齿槽补偿
  都在驱动器 flash 里（`action.zero`、`config.p_min/p_max`、`config.gr`），
  主机只维护"关节名 ↔ 驱动器序列号/方向"的绑定。

## 架构

```
LeRobot 主线程 30 Hz        ServoLoop 线程 100 Hz（rmc.realtime）
  get_observation() ──► 缓存   目标插值 → CSP 帧 → 总线
  send_action(rad)  ──► 目标   8B 响应 → 缓存（零总线等待）
                              每拍都发（目标没变就重发同一帧 = 隐式 keepalive）
```

- 读不走 SDO：6 轴读 3 个信号要 36 帧（≈5 ms）且固件在主循环排队；控制帧反馈
  每轴每拍只要 2 帧，30 Hz 占 5% 总线。
- 写不阻塞：策略推理 50–200 ms 期间伺服线程照常发，驱动器不会因命令超时卸力。
  ⚠ 这只在伺服线程活着时成立；宿主进程挂了超过 `can_timeout` 仍然会卸力。
- 12 bit MIT 帧不用于 v1（kp/kd 量化误差 + 把刚度塞进 action 会污染数据集）；
  需要柔顺时得改 `bus.py` 里 `ServoLoop(mode=...)`（没有做成配置项）。

## 配置

| 字段 | 默认 | 说明 |
|---|---|---|
| `interface` / `channel` | `socketcan` / `can0` | 量产目标；Windows 台架用 `slcan` / `COM7` |
| `bitrate` | `1000000` | 必须等于驱动器 `config.can_baud` |
| `fd` / `data_bitrate` | `False` / `5000000` | `config.can_baud > 1M` 时开 |
| `node_ids` | `{"joint1": 1}` | 关节名 → `config.can_id` |
| `direction` | `{}` | 关节名 → ±1 |
| `control_rate_hz` | `100` | 伺服线程频率（不是策略 fps） |
| `max_relative_target` | `0.1` | rad，单周期最大相对目标（安全限幅） |
| `input_mode` | `5` | 连接期写入；5 = 梯形规划，30 Hz 主机必需 |
| `can_timeout_ms` | `300` | 出厂 100 ms 对策略推理太紧 |
| `use_degrees` | `False` | 只影响对外单位，总线内部仍 rad |
| `simulate` | `False` | 无硬件跑 CI / 单测 |

## 无硬件测试

```bash
pip install -e ".[test]"           # 或在已装环境里 pip install pytest
python -m pytest tests -q
```

覆盖：配置注册、离线 features、仿真连接、`max_relative_target` 限幅、
度/弧度换算、`CyberBeastBus` 的缓存映射与方向翻转、SDO 兜底、NaN 拒绝、
feature 顺序、多轴遥控端错相。

实测（2026-11-30，venv + lerobot 0.7.0）：**14 passed**；`lerobot-teleoperate
--robot.type=cyberbeast_arm --robot.simulate=true --teleop.type=keyboard
--fps=30` 跑 3 s，实测 **29.93 Hz**、超预算 tick 0/89、`observe` 0.03 ms、
`send` 0.01 ms。

复现环境：

```bash
python -m venv .venv                       # 需要 Python >=3.12
.venv/Scripts/pip install -i https://pypi.tuna.tsinghua.edu.cn/simple lerobot
.venv/Scripts/pip install -e tools/rmc
.venv/Scripts/pip install -e "tools/lerobot_robot_cyberbeast[test,keyboard]" --no-deps
```

## 遥操作与采数据集

单轴台架没有主臂，所以包里自带两个遥控端（注册进 LeRobot 的 `--teleop.type`）：

| 类型 | 用途 |
|---|---|
| `cyberbeast_keyboard` | ←/→ 方向键增减目标位置，按住连续变化（人在台架前用） |
| `cyberbeast_script` | 正弦 / 三角 / 方波自动跑（无人值守、CI、复现演示） |

先装 dataset 依赖（`lerobot[dataset]`，会带 datasets / pyarrow / av / torchcodec）：

```bash
.venv/Scripts/pip install -i https://pypi.tuna.tsinghua.edu.cn/simple "lerobot[dataset]"
```

### 交互遥操作（键盘）

```bash
.venv/Scripts/lerobot-teleoperate --robot.type=cyberbeast_arm \
  --robot.interface=slcan --robot.channel=COM4 \
  --robot.velocity_limit=2.0 --robot.max_relative_target=0.05 \
  --teleop.type=cyberbeast_keyboard --teleop.step=0.005 \
  --fps=30
```

方向键 → 关节缓慢左右移动；`Ctrl+C` 退出（会回到 MENU、关栅）。
`teleop.step` 是"每个 tick 的增量"，10 ms 级的连续按键不会失控；再叠加
`max_relative_target` 兜底。

### 录数据集（脚本轨迹，可无人值守）

```bash
.venv/Scripts/lerobot-record --robot.type=cyberbeast_arm \
  --robot.interface=slcan --robot.channel=COM4 \
  --robot.velocity_limit=2.0 --robot.input_mode=5 --robot.can_timeout_ms=300 \
  --teleop.type=cyberbeast_script \
  --teleop.amplitude=0.15 --teleop.period_s=4 --teleop.start_delay_s=1.0 \
  --dataset.repo_id=cyberbeast/bench_sine \
  --dataset.single_task="single joint sine tracking" \
  --dataset.num_episodes=1 --dataset.episode_time_s=6 --dataset.reset_time_s=1 \
  --dataset.push_to_hub=false --dataset.video=false --dataset.no_stamp=true \
  --dataset.root="$HF_LEROBOT_HOME/datasets/bench2" \
  --play_sounds=false
```

录完在 `--dataset.root` 下得到标准 LeRobot 数据集：

```
bench2/
├── data/chunk-000/file-000.parquet   # action / observation.state / timestamp / episode_index …
├── meta/info.json                    # fps、帧数、features
├── meta/stats.json                   # 每维的 min/max/mean/std（训练归一化用）
└── meta/tasks.parquet
```

单关节的 schema 是 `observation.state = [pos, vel]`（rad、rad/s）、
`action = pos`（rad）。

### 多轴（双电机台架）

多轴把 `node_ids` 填全即可（每个轴会各自读自己的 `p_max/i_max/gr` 来解码 MIT
响应）；**各节点固件版本必须一致**，否则拒绝连接（端点表可能不同，会静默读错；
确实要混装设 `allow_mixed_firmware=true`）。建议用 YAML 配置文件（`--config_path`），
列表/字典字段比命令行好写：

```yaml
robot:
  type: cyberbeast_arm
  interface: slcan
  channel: COM4
  node_ids: {joint1: 1, joint2: 2}
  velocity_limit: 0.3
  max_relative_target: 0.01
  input_mode: 5
  can_timeout_ms: 300
teleop:
  type: cyberbeast_script
  joints: [joint1, joint2]
  amplitude: 0.05
  period_s: 4
  phase_offset_s: 0.5
  amplitudes: {joint2: 0.02}     # 未固定的电机用更小加速度
  periods: {joint2: 8}
dataset:
  repo_id: cyberbeast/bench_2axis
  single_task: gentle two-axis sine tracking
  root: D:/.../.hfhome/datasets/bench2axis
  num_episodes: 2
  episode_time_s: 8
  reset_time_s: 2
  fps: 30
  video: false
  push_to_hub: false
  no_stamp: true
play_sounds: false
```

⚠ **多轴 `observation.state` 的顺序是"先所有 pos，再所有 vel"**：

```
[joint1.pos, joint2.pos, joint1.vel, joint2.vel]
```

不是按关节交替。读 parquet 时按这个顺序取列，否则会把 j2.pos 当成 j1.vel。

台架上的实测（node1 固定 / node2 未固定，`p_max=1`、`v_max=2`、`i_max=5`）：

| 项目 | 结果 |
|---|---|
| 双轴 `connect()` | 2.83 s |
| 未固定电机静态保持 6 s | 峰峰值 0.2 mrad |
| 双轴 ±0.05 / ±0.02 rad 正弦 | 跟踪误差 6–7 mrad，相关系数 0.96 / 0.975 |
| 双轴数据集 | 360 帧 / 2 episodes，29.93 Hz |
| `DataLoader` | `action (8,2)`、`state (8,4)`，可直接喂训练 |

**Windows 上必须加 `--play_sounds=false`**：LeRobot 结束时会用 PowerShell 的
`System.Speech` 念一句 "Stop recording"，在非交互/无语音组件的环境里会抛
`CalledProcessError`（数据其实已经存好，只是进程以非零码退出）。

**关于 episode 边界的相位**：脚本遥控端的时间轴从 `connect()` 开始，所以每条
episode 起始相位取决于连接/建数据集耗时，首帧可能有一个小阶跃（我们的实测是
前 3 帧、|vel| 到 2.6 rad/s，其余 p99 只有 0.63）。要干净数据就一次录 1 条，
或让 `reset_time_s` 是 `period_s` 的整数倍并用 `start_delay_s` 对齐。

### 看数据

```bash
.venv/Scripts/python -c "import pandas as pd; df=pd.read_parquet(r'<root>/data/chunk-000/file-000.parquet'); print(df.head()); print(len(df))"
# 或 LeRobot 自带的可视化（需要额外依赖）
.venv/Scripts/lerobot-dataset-viz --repo-id cyberbeast/bench_sine --root <root>
```

## 真机实测（COM4 / CyberBeast USB2CAN / fw 1.0.7 / Classic 1 Mbit）

| 项目 | 结果 |
|---|---|
| 连接 | 2.7 s（描述符 + 量程 + 标定 + 使能） |
| 20 s 保持（策略线程每 2 s 才动一次） | 漂移 ±0.4 mrad，温度 30/35 °C |
| ±0.02 rad 阶跃 ×5 → 回位 | 跟踪误差 1.4–3.4 mrad，回位残差 0.0 mrad |
| `lerobot-teleoperate`（键盘无按键） | 29.53 Hz / 5 s，0 超预算 tick |

### 固件要求（重要）

MIT 响应里的位置量程必须和主机一致：

- 固件 ≥ `dcf3be0`：`p_max=0` 时按 ±12.5 rad 编解码，直接可用。
- 更老的固件（例如板子上的 1.0.7）：`p_max=0` 时按 ±1 rad 编码，主机按 12.5
  解码会**饱和读错**（关节不动，但观测永远是 12.5）。

两种处理，任选其一：

```bash
rmc set config.p_max 12        # 临时：让两边量程一致（RAM，掉电恢复）
# 或刷带 CB_MIT_POS_MAX 修正的固件（根治）
```

插件在 `connect()` 里会做量程自检：不一致直接报错，不会静默读错角度。
把关节真实行程写进 `config.p_max` 本来就是推荐做法（软限位 + 量程一致）。

### 单位与 NaN

- 对外 `*.pos` / `*.vel` 一律 rad（`use_degrees` 只做显示换算）。
- `send_action` / 总线写 / `ServoLoop` 三处都拒绝 NaN/Inf；缓存还没热时位置
  会退化到一次 SDO 读，绝不把 NaN 交给策略。

## 真机前检查（单轴台架）

```bash
rmc bench --channel COM7 --can-id 1                 # 只读检查
rmc bench --channel COM7 --can-id 1 --enable \
          --profile sine --amplitude 0.1 --duration 10
```

`rmc bench` 与这个插件共用同一套 `rmc.realtime` 帧层；bench 里的"最大间隔/
丢弃帧"指标就是插件的实时性上限。

## 已知边界（骨架阶段）

- 只用 CSP 单播；FD 八槽广播（0x80–0x81）还没接（单播在 FD 下会发 12 字节帧）。
- 相机走 LeRobot 的 `make_cameras_from_configs`，未在真机上验证。
- `use_degrees` 只做单位换算，限幅仍按 rad 配置。
- 没有扭矩传感；`Present_Current` 是 i_q 估计。
- 多轴要求各节点固件版本一致（不一致会拒绝连接，见 `allow_mixed_firmware`）。

## 许可证

MIT，见 [LICENSE](LICENSE)。`robot_mc` 固件本体同样是 MIT。
