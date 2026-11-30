"""无硬件仿真总线：给 CI / 没接电机的机器用（`--robot.simulate=true`）。

它不实现真实的 CAN，只实现 `MotorsBusBase` 的读写语义 + 一阶跟随，用来验证
Robot 层的特征契约、限幅、单位换算和标定流程。真机行为由 `bus.CyberBeastBus`
负责。
"""

import time

from lerobot.motors.motors_bus import Motor, MotorsBusBase

from .bus import (
    GOAL_POSITION, PRESENT_CURRENT, PRESENT_ERROR, PRESENT_POSITION,
    PRESENT_TEMPERATURE, PRESENT_VELOCITY, SUPPORTED_READ,
)


class SimCyberBeastBus(MotorsBusBase):
    def __init__(self, config, motors=None):
        self.config = config
        self.node_ids = dict(config.node_ids)
        if motors is None:
            from lerobot.motors.motors_bus import MotorNormMode
            motors = {name: Motor(id=node, model="cyberbeast_sim",
                                  norm_mode=MotorNormMode.DEGREES)
                      for name, node in self.node_ids.items()}
        super().__init__(port="sim", motors=motors, calibration=None)
        self._pos = {name: 0.0 for name in self.node_ids}
        self._target = dict(self._pos)
        self._vel = {name: 0.0 for name in self.node_ids}
        self._last = time.monotonic()
        self._connected = False
        self._enabled = False
        self._calibration = {}
        self.v_max = 5.0

    def connect(self, handshake: bool = True) -> None:
        self._connected = True
        self._last = time.monotonic()

    def disconnect(self, disable_torque: bool = True) -> None:
        if disable_torque:
            self.disable_torque()
        self._connected = False

    @property
    def is_connected(self) -> bool:
        return self._connected

    def _advance(self):
        now = time.monotonic()
        dt = min(max(now - self._last, 0.0), 0.1)
        self._last = now
        if not self._enabled or dt <= 0:
            return
        for name in self.node_ids:
            delta = self._target[name] - self._pos[name]
            step = self.v_max * dt
            move = max(-step, min(step, delta))
            self._pos[name] += move
            self._vel[name] = move / dt

    def read(self, data_name, motor, **kwargs):
        return self._read_one(data_name, motor)

    def _read_one(self, data_name, name):
        self._advance()
        if data_name == PRESENT_POSITION:
            return self._pos[name]
        if data_name == PRESENT_VELOCITY:
            return self._vel[name]
        if data_name == PRESENT_CURRENT:
            return 0.0
        if data_name == PRESENT_TEMPERATURE:
            return 30.0
        if data_name == PRESENT_ERROR:
            return 0
        raise KeyError("不支持的数据名: %s" % data_name)

    def sync_read(self, data_name, motors=None, **kwargs):
        if data_name not in SUPPORTED_READ:
            raise KeyError("不支持的数据名: %s" % data_name)
        return {name: self._read_one(data_name, name)
                for name in self._names(motors)}

    def write(self, data_name, motor, value, **kwargs):
        if data_name != GOAL_POSITION:
            raise KeyError("只支持写 %s" % GOAL_POSITION)
        self._advance()
        self._target[motor] = float(value)

    def sync_write(self, data_name, values, **kwargs):
        for name, value in values.items():
            self.write(data_name, name, value)

    def _names(self, motors):
        if motors is None:
            return list(self.node_ids)
        if isinstance(motors, str):
            return [motors]
        return list(motors)

    def enable_torque(self, motors=None, num_retry: int = 0):
        self._enabled = True

    def disable_torque(self, motors=None, num_retry: int = 0):
        self._enabled = False

    def configure(self):
        return None

    def calibrate(self):
        from .config import JointCalibration
        self._calibration = {
            name: JointCalibration(node_id=node, serial_number=None)
            for name, node in self.node_ids.items()
        }

    @property
    def is_calibrated(self):
        return bool(self._calibration)

    def read_calibration(self):
        return dict(self._calibration)

    def write_calibration(self, calibration_dict, cache: bool = True):
        self._calibration = dict(calibration_dict)
