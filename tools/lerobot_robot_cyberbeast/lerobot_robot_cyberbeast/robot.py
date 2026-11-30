"""`Robot` 实现：一个 CyberBeast 关节臂。

`send_action` 只做三件事：换单位 → `max_relative_target` 限幅 → 写目标。
真正的 100 Hz 插值/下发在 `bus.ServoLoop`，所以这里永远不会阻塞策略循环。
"""

import math

from lerobot.robots.robot import Robot

from .bus import (
    GOAL_POSITION, PRESENT_POSITION, PRESENT_VELOCITY, CyberBeastBus,
)
from .config import CyberBeastArmConfig


class CyberBeastArm(Robot):
    config_class = CyberBeastArmConfig
    name = "cyberbeast_arm"

    def __init__(self, config: CyberBeastArmConfig):
        super().__init__(config)
        self.config = config
        self.bus = self._make_bus(config)
        self.cameras = self._make_cameras(config)

    # ------------------------------------------------------------------
    # 构造辅助
    # ------------------------------------------------------------------

    def _make_bus(self, config):
        if config.simulate:
            from .sim import SimCyberBeastBus
            return SimCyberBeastBus(config)
        # 把基类算好的 calibration_dir 传下去：默认情况下 config.calibration_dir
        # 是 None，直接用它会让 calibrate() 静默不落盘。
        return CyberBeastBus(config, calibration_dir=self.calibration_dir)

    def _make_cameras(self, config):
        if not config.cameras:
            return {}
        from lerobot.cameras.utils import make_cameras_from_configs
        return make_cameras_from_configs(config.cameras)

    # ------------------------------------------------------------------
    # features（未连接时也必须可调用）
    # ------------------------------------------------------------------

    @property
    def _motors_ft(self):
        return {f"{name}.pos": float for name in self.config.node_ids}

    @property
    def _cameras_ft(self):
        out = {}
        for name, cam in self.cameras.items():
            out[name] = (cam.height, cam.width, 3)
        return out

    @property
    def observation_features(self):
        feats = dict(self._motors_ft)
        feats.update({k.replace(".pos", ".vel"): float
                      for k in self._motors_ft})
        feats.update(self._cameras_ft)
        return feats

    @property
    def action_features(self):
        return dict(self._motors_ft)

    # ------------------------------------------------------------------
    # 连接 / 标定 / 配置
    # ------------------------------------------------------------------

    @property
    def is_connected(self) -> bool:
        return self.bus.is_connected

    def connect(self, calibrate: bool = True) -> None:
        if self.is_connected:
            return
        opened_cameras = []
        try:
            self.bus.connect()
            self.configure()
            if calibrate and not self.is_calibrated:
                self.calibrate()
            # 相机在使能之前连：相机打不开就别把关节留在 MOTOR（门极开着）
            for cam in self.cameras.values():
                cam.connect()
                opened_cameras.append(cam)
            self.bus.enable_torque()
        except Exception:
            for cam in opened_cameras:
                try:
                    cam.disconnect()
                except Exception:
                    pass
            self.bus.disconnect()
            raise

    @property
    def is_calibrated(self) -> bool:
        return bool(getattr(self.bus, "is_calibrated", False))

    def calibrate(self) -> None:
        self.bus.calibrate()

    def configure(self) -> None:
        self.bus.configure()

    def disconnect(self) -> None:
        for cam in self.cameras.values():
            cam.disconnect()
        self.bus.disconnect()

    # ------------------------------------------------------------------
    # 观测 / 动作
    # ------------------------------------------------------------------

    def get_observation(self) -> dict:
        pos = self.bus.sync_read(PRESENT_POSITION)
        vel = self.bus.sync_read(PRESENT_VELOCITY)
        obs = {}
        for name in self.config.node_ids:
            obs[f"{name}.pos"] = self._to_user(pos.get(name, float("nan")))
            obs[f"{name}.vel"] = self._to_user(vel.get(name, float("nan")), rate=True)
        for name, cam in self.cameras.items():
            obs[name] = cam.async_read()
        return obs

    def send_action(self, action: dict) -> dict:
        """返回**实际下发**的目标（限幅后），不是入参。"""
        current = self.bus.sync_read(PRESENT_POSITION)
        target = {}
        limit = self.config.max_relative_target
        for name in self.config.node_ids:
            key = f"{name}.pos"
            if key not in action:
                continue
            goal = float(action[key])
            if goal != goal or goal in (float("inf"), float("-inf")):
                raise ValueError("send_action: %s 收到 NaN/Inf" % key)
            if limit is not None:
                now = float(current.get(name, float("nan")))
                if now != now:
                    # 读不到当前位置就没法做相对限幅；宁可拒发也不能盲目下发
                    raise RuntimeError(
                        "send_action: 读不到 %s 的当前位置，拒绝下发安全限幅外的目标"
                        % name)
                # 用户侧单位换算成 rad 再限幅，与 config 的 rad 语义一致
                now_user = self._to_user(now)
                lim = limit * (180.0 / math.pi) if self.config.use_degrees else limit
                goal = min(now_user + lim, max(now_user - lim, goal))
            target[name] = self._from_user(goal)
        self.bus.sync_write(GOAL_POSITION, target)
        return {f"{name}.pos": self._to_user(value)
                for name, value in target.items()}

    # ------------------------------------------------------------------
    # 单位
    # ------------------------------------------------------------------

    def _to_user(self, value, rate=False):
        if not self.config.use_degrees:
            return value
        return value * 180.0 / math.pi

    def _from_user(self, value):
        if not self.config.use_degrees:
            return value
        return value * math.pi / 180.0
