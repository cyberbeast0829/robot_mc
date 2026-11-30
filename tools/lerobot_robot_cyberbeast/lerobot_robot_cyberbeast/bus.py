"""CYBERBEAST 总线：把 `rmc.realtime` 的伺服层包成 LeRobot 的 `MotorsBusBase`。

三条设计要点（都是上一轮分析的结论，别改回去）：

1. **读走缓存，不走 SDO。** SDO 是"一问一答"，6 轴读 3 个信号要 48 帧 ≈ 6.7 ms
   而且固件在主循环里排队；控制帧自带的 8B 响应（位置/速度/电流/错误/温度）
   每轴每拍 2 帧就够，30 Hz 只占 5% 总线。
2. **写只更新目标，不阻塞。** `ServoLoop` 线程按 `control_rate_hz` 插值下发，
   主线程（策略推理 50–200 ms）卡住时它继续发最后一拍目标 = keepalive，
   驱动器 100/300 ms 命令超时不会触发卸力。
3. **一个读线程独占物理总线。** SDO 应答按节点分流给各自的 `CanLink`，
   控制帧/心跳进状态缓存；两边不会互相吃帧。
"""

import logging
import math
import time

from lerobot.motors.motors_bus import Motor, MotorsBusBase

from .config import JointCalibration

logger = logging.getLogger(__name__)

# 数据名（LeRobot 的 robot 代码按这些名字调用）
PRESENT_POSITION = "Present_Position"      # rad，输出轴
PRESENT_VELOCITY = "Present_Velocity"      # rad/s，输出轴
PRESENT_CURRENT = "Present_Current"        # A，电机端
PRESENT_TEMPERATURE = "Present_Temperature"
PRESENT_ERROR = "Status_Error"             # MIT 响应的错误 nibble
GOAL_POSITION = "Goal_Position"            # rad，输出轴

SUPPORTED_READ = {
    PRESENT_POSITION, PRESENT_VELOCITY, PRESENT_CURRENT,
    PRESENT_TEMPERATURE, PRESENT_ERROR,
}

FSM_MENU = 0
FSM_MOTOR = 2


class CyberBeastBus(MotorsBusBase):
    """真实硬件。一个 `CyberBeastMaster` + 每关节一条 `CanLink`。"""

    def __init__(self, config, motors: dict[str, Motor] | None = None,
                 calibration_dir=None):
        self.config = config
        self.node_ids = dict(config.node_ids)
        # 基类 Robot 已经算好了 calibration_dir（默认 ~/.cache/... 或 config 指定），
        # 这里显式接住它；不要再退回 config.calibration_dir（多轴/默认情况下是 None，
        # 那样 calibrate() 会静默不落盘）。
        self._calibration_dir = calibration_dir or config.calibration_dir
        _validate_joints(self.node_ids, config.direction)
        if motors is None:
            motors = {name: Motor(id=node, model="cyberbeast",
                                  norm_mode=_norm_mode())
                      for name, node in self.node_ids.items()}
        super().__init__(port="%s:%s" % (config.interface, config.channel),
                         motors=motors)
        self._bus = None
        self._master = None
        self._loop = None
        self._devices = {}
        self._ranges = {}
        self._i_max = {}
        self._vel_max = 65.0
        self._dir = {name: int(config.direction.get(name, 1)) or 1
                     for name in self.node_ids}
        self._calibration = {}
        self._slow = {}
        self._enabled = False

    # ------------------------------------------------------------------
    # 生命周期
    # ------------------------------------------------------------------

    def connect(self, handshake: bool = True) -> None:
        if self.is_connected:
            return
        from rmc.device import Device
        from rmc.realtime import CyberBeastMaster, ServoLoop, open_bus
        from rmc.transport.can import CanLink

        cfg = self.config
        try:
            self._bus = open_bus(cfg.interface, cfg.channel, cfg.bitrate, cfg.fd,
                                 cfg.data_bitrate, cfg.tty_baudrate)
            self._master = CyberBeastMaster(self._bus,
                                            master_id=cfg.master_id).start()

            for name, node in self.node_ids.items():
                link = CanLink(interface=cfg.interface, channel=cfg.channel,
                               bitrate=cfg.bitrate, fd=cfg.fd,
                               data_bitrate=cfg.data_bitrate, node_id=node,
                               master_id=cfg.master_id,
                               timeout=cfg.sdo_timeout_s,
                               bus=self._master.view_for(node))
                self._devices[name] = Device(link=link)

            self._fetch_descriptors()
            self._load_limits()
            self._load_calibration()
            self._check_identity()
            self._check_position_scale()

            self._loop = ServoLoop(
                self._master, self.node_ids,
                rate=cfg.control_rate_hz, mode="csp",
                i_max=self._i_max, ranges=self._ranges,
                vel_limit=cfg.velocity_limit or self._vel_max,
                fd=cfg.fd)
        except Exception:
            # 半途失败不能把总线/线程留在后台（否则下一个人打不开 COM 口）
            self.disconnect(disable_torque=False)
            raise

    def disconnect(self, disable_torque: bool = True) -> None:
        if self._loop is not None:
            self._loop.stop()
            self._loop = None
        if disable_torque and self._enabled:
            self.disable_torque()
        self._enabled = False
        if self._master is not None:
            self._master.stop()
        if self._bus is not None:
            try:
                self._bus.close()
            except Exception:
                pass
        self._master = None
        self._bus = None
        self._devices = {}
        self._slow = {}

    @property
    def is_connected(self) -> bool:
        return self._master is not None and self._bus is not None

    # ------------------------------------------------------------------
    # 连接期：描述符 / 量程 / 标定 / 配置
    # ------------------------------------------------------------------

    def _fetch_descriptors(self):
        """描述符只拉一次，但**必须确认各节点固件一致**再复制。

        描述符就是 SDO 的端点表（id → 名称/类型）。节点固件不同、端点表不同时，
        复制过去的表会让读写落到错误的 id 上，静默读错值——所以这里先比版本，
        不一致就拒绝连接（除非显式允许混装固件）。
        """
        devices = list(self._devices.values())
        devices[0].fetch_descriptor()
        first = devices[0]
        versions = [self._firmware_tuple(first)]
        for dev in devices[1:]:
            versions.append(self._firmware_tuple(dev))
            dev.descriptor = first.descriptor
            dev.by_name = first.by_name
            dev.by_id = first.by_id
            dev.json_crc = first.json_crc
            # 各节点序列号不同，不能复制 _serial_number_loaded
            dev._serial_number_loaded = False
        if len(set(versions)) > 1 and not self.config.allow_mixed_firmware:
            names = list(self.node_ids)
            raise RuntimeError(
                "各节点的固件版本不一致：%s。SDO 端点表可能不同，拒绝连接；"
                "确实要混装请设 allow_mixed_firmware=true"
                % ", ".join("%s=%s" % (n, ".".join(map(str, v)))
                            for n, v in zip(names, versions, strict=False)))

    @staticmethod
    def _firmware_tuple(dev):
        values = []
        for key in ("major", "minor", "revision", "unreleased"):
            name = "system.fw_version_" + key
            try:
                values.append(int(dev.read(name)))
            except Exception:
                values.append(-1)
        return tuple(values)

    def _read_param(self, dev, name, default=None):
        try:
            return dev.read(name)
        except Exception:
            if default is None:
                raise
            return default

    def _load_limits(self):
        """每个关节自己的量程：不同模组的 p_max/i_max/gr 可以不同。"""
        from rmc.realtime import CB_MIT_POS_MAX, MitRanges

        self._ranges = {}
        self._i_max = {}
        for name, dev in self._devices.items():
            p_max = float(self._read_param(dev, "config.p_max", 0.0))
            v_max = float(self._read_param(dev, "config.v_max", 65.0))
            kp_max = float(self._read_param(dev, "config.kp_max", 500.0))
            kd_max = float(self._read_param(dev, "config.kd_max", 5.0))
            i_max = float(self._read_param(dev, "config.i_max", 12.0))
            gr = float(self._read_param(dev, "config.gr", 1.0)) or 1.0
            kt = float(self._read_param(dev, "config.kt", 1.0)) or 1.0
            tau_max = float(self._read_param(dev, "config.mit_tau_max", 0.0)) or (
                i_max * kt * gr)
            ranges = MitRanges(
                pos_max=p_max if p_max > 0 else CB_MIT_POS_MAX,
                vel_max=v_max, kp_max=kp_max, kd_max=kd_max, tau_max=tau_max,
                cur_max=i_max * gr)
            self._ranges[name] = ranges
            self._i_max[name] = i_max
            self._master.set_ranges(ranges, node=self.node_ids[name])
            self._vel_max = min(getattr(self, "_vel_max", v_max), v_max)

    def _ranges_of(self, name):
        return self._ranges[name]

    def _load_calibration(self):
        """从本地标定 JSON 读"关节 ↔ 序列号/方向"绑定（没有就是空）。"""
        import json
        import os
        path = self._calibration_dir
        if path is None:
            return
        path = os.path.join(str(path), "cyberbeast.json")
        if os.path.isfile(path):
            with open(path, encoding="utf-8") as handle:
                raw = json.load(handle)
            self._calibration = {
                name: JointCalibration.from_dict(data)
                for name, data in raw.get("joints", {}).items()
            }
            for name, cal in self._calibration.items():
                if name in self._dir:
                    self._dir[name] = int(cal.direction) or 1

    def _check_identity(self):
        """node_id 认错了就是"动错关节"。默认只告警；`require_bound_serial=true`
        时才拒绝连接（换过驱动器还没重新 calibrate 的台架不该被卡死）。"""
        for name, dev in self._devices.items():
            serial = dev.read_serial_number()
            cal = self._calibration.get(name)
            if cal is None or not cal.serial_number or not serial:
                continue
            if cal.serial_number != serial:
                message = ("关节 %s 绑定的驱动器序列号 0x%016X，实际是 0x%016X；"
                           "换过驱动器就重跑 calibrate 或改标定文件"
                           % (name, cal.serial_number, serial))
                if self.config.require_bound_serial:
                    raise RuntimeError(message)
                logger.warning(message)

    def _check_position_scale(self):
        """MIT 响应里的位置量程必须和主机一致，否则角度会整体缩错/饱和。

        出厂 `config.p_max = 0` 时：新固件（dcf3be0 之后）用 ±12.5 rad 编解码，
        老固件用 ±1 rad。两边不一致时，主机会读到 12.5（饱和）而真实位置是
        8.6 —— 我们在真机上踩过：表现为"目标不动但观测永远是 12.5"。

        做法：先把所有节点打回 MENU（门极关闭），再用**很小**的电流限幅发一帧
        CSP，对比 SDO 位置与 MIT 解出的位置。阈值随位置放大——量程错时误差是
        pos×(12.5/1−1)，位置越小绝对误差越小，固定 0.05 rad 会漏掉近零位。
        """
        for dev in self._devices.values():
            try:
                dev.call("action.idle_mode")
            except Exception:
                pass
        if not self._wait_mode(FSM_MENU, 1.0):
            raise RuntimeError("量程自检前无法让所有节点回到 MENU_MODE")

        for name, dev in self._devices.items():
            node = self.node_ids[name]
            pos = float(dev.read("telemetry.position"))
            pos_max = self._ranges[name].pos_max
            if abs(pos) > 0.9 * pos_max:
                # 位置已经超出 MIT 位域能表示的范围，编码必然饱和，这时候
                # 没法分辨"量程错"和"位置太远"。先告警，别把合法的大位置判死。
                logger.warning(
                    "关节 %s 位置 %.3f rad 超出 MIT 编码范围 ±%.1f，跳过量程自检；"
                    "建议先 action.zero 或把 config.p_max 设成真实行程",
                    name, pos, pos_max)
                continue
            amps = min(self._i_max[name], 1.0)      # 门极已关，这里只是保险
            self._master.send_csp(node, deg=pos * 180.0 / math.pi, rpm=0.0,
                                  amps=amps)
            deadline = time.time() + 0.3
            state = None
            while time.time() < deadline:
                state = self._master.state(node)
                if state and "pos" in state:
                    break
                time.sleep(0.01)
            if not state or "pos" not in state:
                raise RuntimeError(
                    "发控制帧后没收到反馈：检查 CYBERBEAST 协议/波特率/终端电阻")
            diff = abs(state["pos"] - pos)
            if diff > 0.01 + 0.1 * abs(pos):
                raise RuntimeError(
                    "MIT 位置量程不一致（%s）：SDO 读到 %.4f rad，MIT 响应解出 %.4f rad。"
                    "老固件（< dcf3be0）在 p_max=0 时按 ±1 rad 编码，而主机按 "
                    "±%.1f 解码。两种修法：刷带 CB_MIT_POS_MAX 修正的固件，"
                    "或先写一个非零的 config.p_max（例如 12）再启用。"
                    % (name, pos, state["pos"], self._ranges[name].pos_max))

    # ------------------------------------------------------------------
    # 配置（幂等，在使能之前调用）
    # ------------------------------------------------------------------

    def configure(self) -> None:
        if not self.is_connected:
            raise RuntimeError("configure() 需要先 connect()")
        cfg = self.config
        if not cfg.configure_on_connect:
            return
        writes = []
        if cfg.input_mode is not None:
            writes.append(("config.input_mode", cfg.input_mode))
        if cfg.can_timeout_ms is not None:
            writes.append(("config.can_timeout", cfg.can_timeout_ms))
        if cfg.pos_gain is not None:
            writes.append(("config.pos_gain", cfg.pos_gain))
        if not writes:
            return
        for dev in self._devices.values():
            for endpoint, value in writes:
                dev.write(endpoint, value, verify=True)
        if cfg.save_config:
            # 每个节点都要存：只存第一个会让其余关节的 input_mode/can_timeout
            # 停在 RAM 里，掉电就回默认值。
            for dev in self._devices.values():
                dev.call("action.save")

    # ------------------------------------------------------------------
    # 使能 / 失能
    # ------------------------------------------------------------------

    def enable_torque(self, motors=None, num_retry: int = 0) -> None:
        if not self.is_connected:
            raise RuntimeError("enable_torque() 需要先 connect()")
        if self._enabled:
            return
        for dev in self._devices.values():
            dev.call("action.clear_fault")
        if not self._wait_mode(FSM_MENU, 2.0):
            raise RuntimeError(
                "清故障后没有全部回到 MENU_MODE：先 `rmc get telemetry.fault` 看故障位")
        for dev in self._devices.values():
            dev.call("action.motor_mode")
        if not self._wait_mode(FSM_MOTOR, 2.0):
            raise RuntimeError(
                "进不了 MOTOR_MODE：多半是未标定（config.pre_calibrated=0）"
                "或有锁存故障；先 `rmc get telemetry.fault`")
        self._seed_loop()
        self._loop.start()
        # 第一帧反馈没回来之前，缓存里没有位置；上层一旦在此时读观测就会拿到
        # NaN（老版本会把它当目标下发）。这里等反馈到位再算"使能完成"。
        if not self._wait_state(0.5):
            self._loop.stop()
            raise RuntimeError(
                "使能后 0.5 s 内没有收到控制帧反馈：检查 can_prot/baud、终端电阻，"
                "或 `rmc bench` 是否也读不到状态")
        self._check_closed_loop()
        self._enabled = True

    def _check_closed_loop(self):
        """确认每个节点真的在闭环里，而不是"命令发了、关节没动"。

        固件对任何状态下收到的 CSP/MIT 帧都会回应答，所以"收到反馈"不等于
        "进了 MOTOR_MODE"。这里同时看 FSM 状态和响应里的 ModeState/错误码。
        """
        end = time.time() + 0.5
        while time.time() < end:
            problems = []
            for name, dev in self._devices.items():
                try:
                    if int(dev.read("telemetry.mode")) != FSM_MOTOR:
                        problems.append("%s 不在 MOTOR_MODE" % name)
                        continue
                except Exception as exc:
                    problems.append("%s 读状态失败: %s" % (name, exc))
                    continue
                state = self._state(name) or {}
                if state.get("err", 1) != 0:
                    problems.append("%s 反馈错误 %s" % (name, state.get("err_name")))
                elif state.get("mode") not in (4, 5, 6, 7):
                    problems.append("%s 闭环模式异常（%s）"
                                    % (name, state.get("mode_name")))
            if not problems:
                return
            time.sleep(0.05)
        self._loop.stop()
        for dev in self._devices.values():
            try:
                dev.call("action.idle_mode")
            except Exception:
                pass
        raise RuntimeError("使能后闭环自检失败：%s" % "；".join(problems))

    def disable_torque(self, motors=None, num_retry: int = 0) -> None:
        if self._loop is not None:
            self._loop.stop()
        self._enabled = False
        for dev in self._devices.values():
            try:
                dev.call("action.idle_mode")
            except Exception:
                pass

    def _wait_mode(self, want: int, timeout: float) -> bool:
        """所有节点都要到位；只看第一个节点会漏掉第二个节点使能失败的情况。"""
        end = time.time() + timeout
        while time.time() < end:
            modes = []
            for dev in self._devices.values():
                try:
                    modes.append(int(dev.read("telemetry.mode")))
                except Exception:
                    modes.append(None)
            if modes and all(mode == want for mode in modes):
                return True
            time.sleep(0.05)
        return False

    def _wait_state(self, timeout: float) -> bool:
        end = time.time() + timeout
        while time.time() < end:
            if all(self._state(name) for name in self.node_ids):
                return True
            time.sleep(0.01)
        return False

    def _seed_loop(self):
        """从实测位置起步，避免第一帧把关节拉向 0。读不到就拒绝使能。"""
        for name, dev in self._devices.items():
            pos = float(dev.read("telemetry.position"))
            pos *= self._dir[name]
            self._loop.seed(name, pos)
            self._loop.set_target(name, pos)

    # ------------------------------------------------------------------
    # 读写（缓存，不阻塞）
    # ------------------------------------------------------------------

    def _state(self, name):
        return self._master.state(self.node_ids[name]) if self._master else None

    def read(self, data_name: str, motor: str):
        if motor not in self.node_ids:
            raise KeyError("没有这个关节: %s" % motor)
        return self._read_one(data_name, motor)

    def _read_one(self, data_name, name):
        state = self._state(name)
        value = self._from_state(data_name, state, name) if state else None
        # 刚连上/丢帧时缓存可能是空的或 NaN。对位置绝不能把 NaN 交出去：
        # 上层（策略/遥操作）会拿它当目标，NaN 进 CSP 帧会被固件丢掉，
        # 随后命令超时清零、关节卸力。这里退化到一次 SDO 读，并短暂缓存。
        if value is None or (isinstance(value, float) and value != value):
            value = self._read_slow(data_name, name)
        elif self.state_age(name) > self._STALE_S:
            # 缓存太旧（总线掉了/固件没回帧）：读 SDO 确认真实位置，
            # 而不是把几秒前的旧值当观测继续下发。
            value = self._read_slow(data_name, name)
        return value

    _STALE_S = 0.5

    def state_age(self, name):
        if self._master is None:
            return float("inf")
        age = self._master.state_age(self.node_ids[name])
        return float("inf") if age is None else age

    def _from_state(self, data_name, state, name):
        if data_name == PRESENT_POSITION:
            return state.get("pos", float("nan")) * self._dir[name]
        if data_name == PRESENT_VELOCITY:
            return state.get("vel", float("nan")) * self._dir[name]
        if data_name == PRESENT_CURRENT:
            return state.get("current", float("nan"))
        if data_name == PRESENT_TEMPERATURE:
            return state.get("mot_temp", float("nan"))
        if data_name == PRESENT_ERROR:
            return state.get("err", 0)
        raise KeyError("不支持的数据名: %s" % data_name)

    _SLOW_TTL = 0.02

    def _read_slow(self, data_name, name):
        """SDO 兜底（只在缓存不可用时用，rate 很低）。"""
        cached = self._slow.get((name, data_name))
        now = time.time()
        if cached and now - cached[0] < self._SLOW_TTL:
            return cached[1]
        endpoint = {
            PRESENT_POSITION: "telemetry.position",
            PRESENT_VELOCITY: "telemetry.velocity",
            PRESENT_CURRENT: "telemetry.i_q",
            PRESENT_TEMPERATURE: "telemetry.mot_temp",
        }.get(data_name)
        if endpoint is None:
            return 0
        try:
            value = float(self._devices[name].read(endpoint))
        except Exception:
            value = float("nan")
        if data_name in (PRESENT_POSITION, PRESENT_VELOCITY):
            value *= self._dir[name]
        self._slow[(name, data_name)] = (now, value)
        return value

    def sync_read(self, data_name: str, motors=None, **kwargs) -> dict:
        if data_name not in SUPPORTED_READ:
            raise KeyError("不支持的数据名: %s" % data_name)
        names = self._names(motors)
        return {name: self._read_one(data_name, name) for name in names}

    def write(self, data_name: str, motor: str, value, **kwargs) -> None:
        if data_name != GOAL_POSITION:
            raise KeyError("只支持写 %s（当前 %s）" % (GOAL_POSITION, data_name))
        value = float(value)
        if value != value or value in (float("inf"), float("-inf")):
            raise ValueError("拒绝把 NaN/Inf 作为 %s 的目标" % motor)
        self._loop.set_target(motor, value * self._dir[motor])

    def sync_write(self, data_name: str, values, **kwargs) -> None:
        if data_name != GOAL_POSITION:
            raise KeyError("只支持写 %s（当前 %s）" % (GOAL_POSITION, data_name))
        for name, value in values.items():
            self.write(data_name, name, value)

    def _names(self, motors):
        if motors is None:
            return list(self.node_ids)
        if isinstance(motors, str):
            return [motors]
        return list(motors)

    # ------------------------------------------------------------------
    # 标定
    # ------------------------------------------------------------------

    def read_calibration(self) -> dict:
        return dict(self._calibration)

    def write_calibration(self, calibration_dict, cache: bool = True) -> None:
        import json
        import os

        self._calibration = dict(calibration_dict)
        for name, cal in self._calibration.items():
            self._dir[name] = int(cal.direction) or 1
        path = self._calibration_dir
        if path is not None:
            os.makedirs(str(path), exist_ok=True)
            with open(os.path.join(str(path), "cyberbeast.json"), "w",
                      encoding="utf-8") as handle:
                json.dump({"joints": {n: c.to_dict()
                                      for n, c in self._calibration.items()}},
                          handle, indent=2)

    def calibrate(self) -> None:
        """读序列号建绑定；不改零位（零位在驱动器里，用 `action.zero`）。"""
        calibration = {}
        for name, dev in self._devices.items():
            serial = None
            try:
                serial = dev.read_serial_number()
            except Exception:
                pass
            calibration[name] = JointCalibration(
                node_id=self.node_ids[name], serial_number=serial,
                direction=self._dir[name])
        self.write_calibration(calibration)

    @property
    def is_calibrated(self) -> bool:
        if not self._calibration:
            return False
        if any(name not in self._calibration for name in self.node_ids):
            return False
        if not self.config.require_bound_serial:
            return True
        for name, dev in self._devices.items():
            try:
                if self._calibration[name].serial_number != dev.read_serial_number():
                    return False
            except Exception:
                return False
        return True


def _norm_mode():
    """`Motor.norm_mode` 的占位值——我们不走 counts/度数归一化，读写都是 SI。

    LeRobot 的 `Motor` 只是名字→id 的载体；归一化在 `SerialMotorsBus` 里才发生。
    这里填什么都不会被用到，写 DEGREES 只是为了满足 dataclass 的必填字段。
    """
    from lerobot.motors.motors_bus import MotorNormMode
    return MotorNormMode.DEGREES


def _validate_joints(node_ids, direction):
    """启动前把"会动错关节"的配置挡掉。"""
    if not node_ids:
        raise ValueError("node_ids 不能为空")
    seen = set()
    for name, node in node_ids.items():
        if not isinstance(node, int) or not 1 <= node <= 127:
            raise ValueError("关节 %s 的 node_id 必须是 1..127，收到 %r"
                             % (name, node))
        if node in seen:
            raise ValueError("node_id %d 被多个关节使用" % node)
        seen.add(node)
    for name, value in direction.items():
        if value not in (1, -1):
            raise ValueError("direction[%s] 必须是 +1 或 -1，收到 %r"
                             % (name, value))
