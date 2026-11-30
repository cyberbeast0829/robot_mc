"""配置与标定数据结构。

LeRobot 的 `RobotConfig` 是 draccus 的 ChoiceRegistry：`--robot.type=cyberbeast_arm`
就是靠 `@RobotConfig.register_subclass("cyberbeast_arm")` 找到这里。
"""

from dataclasses import dataclass, field

from lerobot.cameras.configs import CameraConfig
from lerobot.robots.config import RobotConfig


@dataclass
class JointCalibration:
    """一个关节的绑定信息。

    ⚠ 不要套用 LeRobot 的 `MotorCalibration`（counts + 半圈 homing 的舵机语义）。
    我们的零位/软限位/减速比都在驱动器 flash 里（`action.zero` + `config.p_min/
    p_max` + `config.gr`），换主机不丢；这里只记"哪个关节是哪个驱动器"以及装配
    方向，避免把 node_id 当成物理关节。
    """

    node_id: int
    serial_number: int | None = None
    direction: int = 1                  # +1/-1，装配方向
    drive_zero: float = 0.0             # 预留：零位修正（rad，输出轴）

    def to_dict(self):
        return {
            "node_id": self.node_id,
            "serial_number": self.serial_number,
            "direction": self.direction,
            "drive_zero": self.drive_zero,
        }

    @classmethod
    def from_dict(cls, data):
        return cls(
            node_id=int(data["node_id"]),
            serial_number=data.get("serial_number"),
            direction=int(data.get("direction", 1)),
            drive_zero=float(data.get("drive_zero", 0.0)),
        )


@RobotConfig.register_subclass("cyberbeast_arm")
@dataclass
class CyberBeastArmConfig(RobotConfig):
    """一个 CyberBeast 关节臂。

    单位：对外一律 **rad / rad·s⁻¹ / N·m（输出轴）**；`use_degrees` 只影响
    LeRobot 侧显示，总线内部仍然是 rad。
    """

    # ---- 总线 ----
    #: python-can 后端名：socketcan / slcan / pcan / gs_usb …
    interface: str = "socketcan"
    channel: str = "can0"
    bitrate: int = 1_000_000            # 必须等于 config.can_baud
    fd: bool = False                    # config.can_baud > 1M 时置 True
    data_bitrate: int = 5_000_000
    tty_baudrate: int = 115_200         # 只对 FTDI 类 slcan 适配器有意义
    master_id: int = 0xFE
    sdo_timeout_s: float = 0.3

    # ---- 关节 ----
    #: 关节名 → CAN node_id（= 驱动器 config.can_id）
    node_ids: dict[str, int] = field(default_factory=lambda: {"joint1": 1})
    #: 关节名 → ±1，装配方向（不写默认 +1）
    direction: dict[str, int] = field(default_factory=dict)

    # ---- 控制 ----
    control_rate_hz: float = 100.0      # 伺服线程频率（不是策略频率）
    max_relative_target: float | None = 0.1   # rad，单周期最大相对目标
    velocity_limit: float | None = None       # rad/s，插值速度上限（None=用 config.v_max）
    use_degrees: bool = False

    # ---- 连接期写进驱动器（None = 不改）----
    configure_on_connect: bool = True
    input_mode: int | None = 5          # 5 = 梯形规划；30 Hz 主机强烈建议
    can_timeout_ms: int | None = 300    # 出厂 100 ms 对策略推理太紧
    pos_gain: float | None = None
    save_config: bool = False           # 写完是否 action.save（会停 ~1–2 s 写 flash）

    # ---- 标定 ----
    require_bound_serial: bool = False  # True 时序列号对不上就拒绝连接
    # 注：calibration_dir 由 RobotConfig 提供（Path | None），不要在这里覆盖。

    # ---- 兼容性 ----
    #: 默认拒绝"各节点固件版本不一致"的配置（SDO 端点表可能不同，会静默读错）
    allow_mixed_firmware: bool = False

    # ---- 仿真（CI/无硬件）----
    simulate: bool = False

    cameras: dict[str, CameraConfig] = field(default_factory=dict)
