"""没有主臂时可用的两个最小遥控端：键盘（pynput）与脚本轨迹。

LeRobot 的遥控端约定：`get_action()` 返回与机器人 `action_features` 同构的字典，
这里就是 `{"<joint>.pos": rad}`（绝对目标）。`lerobot-record` 每 tick 调一次。

注册名（`--teleop.type=...`）：
    cyberbeast_keyboard   左右方向键增减目标位置（按住连续变化）
    cyberbeast_script     按正弦/三角/方波自动跑，用来在无人值守时采数据

注意：键盘端的目标从 `start_position` 起算，**不会**从驱动器读当前位置（同一个
串口被机器人占着，遥控端打不开第二条链路）。所以开录之前先用脚本/台架把关节
放到 `start_position`（默认 0），否则第一帧会有个被 `max_relative_target` 限幅
的追赶动作。
"""

import math
import time
from dataclasses import dataclass, field

from lerobot.teleoperators.config import TeleoperatorConfig
from lerobot.teleoperators.teleoperator import Teleoperator


@TeleoperatorConfig.register_subclass("cyberbeast_keyboard")
@dataclass
class CyberBeastKeyboardTeleopConfig(TeleoperatorConfig):
    joint: str = "joint1"
    step: float = 0.01          # 每个 tick 的位置增量（rad）
    start_position: float = 0.0
    min_position: float | None = -0.4
    max_position: float | None = 0.4


class CyberBeastKeyboardTeleop(Teleoperator):
    """方向键 → 单关节绝对目标位置。"""

    config_class = CyberBeastKeyboardTeleopConfig
    name = "cyberbeast_keyboard"

    def __init__(self, config: CyberBeastKeyboardTeleopConfig):
        super().__init__(config)
        self.config = config
        self.target = float(config.start_position)
        self._pressed = set()
        self._listener = None

    # ---- 特征 ----
    @property
    def action_features(self) -> dict:
        return {f"{self.config.joint}.pos": float}

    @property
    def feedback_features(self) -> dict:
        return {}

    # ---- 生命周期 ----
    @property
    def is_connected(self) -> bool:
        return self._listener is not None

    def connect(self, calibrate: bool = True) -> None:
        if self._listener is not None:
            return
        from pynput import keyboard

        def on_press(key):
            self._pressed.add(key)

        def on_release(key):
            self._pressed.discard(key)

        self._listener = keyboard.Listener(on_press=on_press,
                                           on_release=on_release)
        self._listener.start()
        print("[cyberbeast_keyboard] ←/→ 控制 %s；Ctrl+C 结束" % self.config.joint)

    def disconnect(self) -> None:
        if self._listener is not None:
            self._listener.stop()
            self._listener = None

    @property
    def is_calibrated(self) -> bool:
        return True

    def calibrate(self) -> None:
        return None

    def configure(self) -> None:
        return None

    # ---- 动作 ----
    def get_action(self) -> dict:
        from pynput import keyboard

        if keyboard.Key.left in self._pressed:
            self.target -= self.config.step
        if keyboard.Key.right in self._pressed:
            self.target += self.config.step
        lo, hi = self.config.min_position, self.config.max_position
        if lo is not None:
            self.target = max(lo, self.target)
        if hi is not None:
            self.target = min(hi, self.target)
        return {f"{self.config.joint}.pos": self.target}

    def send_feedback(self, feedback: dict) -> None:
        return None


@TeleoperatorConfig.register_subclass("cyberbeast_script")
@dataclass
class CyberBeastScriptTeleopConfig(TeleoperatorConfig):
    #: 要驱动的关节名列表（顺序决定 `action_features`）
    joints: list[str] = field(default_factory=lambda: ["joint1"])
    profile: str = "sine"       # sine | triangle | step
    amplitude: float = 0.2      # rad（默认幅值；可被 amplitudes 按关节覆盖）
    period_s: float = 4.0
    center: float = 0.0
    start_delay_s: float = 0.0
    #: 多轴时第 i 个关节额外滞后 i×该值（让各轴动作不同相，数据维度才不冗余）
    phase_offset_s: float = 0.0
    #: 按关节覆盖幅值/周期：未固定的关节用更小的加速度（反力矩会让机体滚动）
    amplitudes: dict[str, float] = field(default_factory=dict)
    periods: dict[str, float] = field(default_factory=dict)


class CyberBeastScriptTeleop(Teleoperator):
    """按时间自动生成的目标（无人值守采数据 / CI）。"""

    config_class = CyberBeastScriptTeleopConfig
    name = "cyberbeast_script"

    def __init__(self, config: CyberBeastScriptTeleopConfig):
        super().__init__(config)
        self.config = config
        self._t0 = None

    @property
    def action_features(self) -> dict:
        return {f"{joint}.pos": float for joint in self.config.joints}

    @property
    def feedback_features(self) -> dict:
        return {}

    @property
    def is_connected(self) -> bool:
        return self._t0 is not None

    def connect(self, calibrate: bool = True) -> None:
        self._t0 = time.monotonic()

    def disconnect(self) -> None:
        self._t0 = None

    @property
    def is_calibrated(self) -> bool:
        return True

    def calibrate(self) -> None:
        return None

    def configure(self) -> None:
        return None

    def _shape(self, phase):
        cfg = self.config
        if cfg.profile == "triangle":
            return 4.0 * abs(phase - 0.5) - 1.0            # -1 → +1 → -1
        if cfg.profile == "step":
            return 1.0 if phase < 0.5 else -1.0
        return math.sin(2.0 * math.pi * phase)             # sine

    def get_action(self) -> dict:
        cfg = self.config
        if self._t0 is None:
            self._t0 = time.monotonic()
        elapsed = time.monotonic() - self._t0 - cfg.start_delay_s
        action = {}
        for index, joint in enumerate(cfg.joints):
            t = max(0.0, elapsed - index * cfg.phase_offset_s)
            period = cfg.periods.get(joint, cfg.period_s)
            amplitude = cfg.amplitudes.get(joint, cfg.amplitude)
            phase = (t / period) % 1.0 if period > 0 else 0.0
            action[f"{joint}.pos"] = cfg.center + amplitude * self._shape(phase)
        return action

    def send_feedback(self, feedback: dict) -> None:
        return None
