"""恢复出厂：写默认值（``action.reset_config``）或删除配置区（``action.erase_config``）。

两种语义：

* ``defaults`` —— 固件把默认值写进 flash（ping-pong 页上仍有一块有效配置），
  ``system.prefs_loaded`` 保持 true、``prefs_sequence`` 递增；
* ``erase`` —— 固件擦掉两页配置，重启后 ``prefs_loaded = false``、
  ``prefs_sequence = 0``，旧固件留下的未知记录也一起消失。

动作本身在固件主循环里执行，应答发出约 0.5 s 后设备复位。所以这里调用动作后
会关掉链路、等设备重启，再按**出厂默认**（CYBERBEAST / Classic 1 Mbit/s /
node 1）重连核对。USB 的 vendor interface 不受 ``usb_proto`` 影响，可以复核；
native CDC（``--port``）在恢复出厂后会切回 SLCAN，无法再跑 endpoint 协议，
这种情况只提示、不重连。
"""

import time

from .errors import EpError

DEFAULT_CAN_BITRATE = 1000000
DEFAULT_CAN_NODE = 1

ACTION_DEFAULTS = "action.reset_config"
ACTION_ERASE = "action.erase_config"


def _action_name(mode):
    if mode == "erase":
        return ACTION_ERASE
    if mode == "defaults":
        return ACTION_DEFAULTS
    raise EpError("未知的恢复出厂模式: %r" % (mode,))


def _close_quietly(device):
    try:
        device.close()
    except Exception:
        pass


def _factory_connection(device):
    """恢复出厂后应该用哪组参数重连。

    返回 ``(kwargs, kind)``；``kind`` 是 ``can`` / ``usb`` / ``cdc`` / ``unknown``。
    """
    from .canopen import CanopenLink
    from .legacy import LegacyLink
    from .transport.can import CanLink
    from .transport.fibre import FibreLink, SerialTransport, UsbTransport

    link = getattr(device, "link", None)
    if isinstance(link, (CanopenLink, LegacyLink)):
        # 恢复出厂后设备回到 CYBERBEAST / 1 Mbit/s / node 1，但物理通道不变。
        return {
            "interface": link.interface,
            "channel": link.channel,
            "bitrate": DEFAULT_CAN_BITRATE,
            "fd": False,
            "data_bitrate": 5000000,
            "node_id": DEFAULT_CAN_NODE,
            "master_id": 0xFE,
            "timeout": link.timeout,
            "tty_baudrate": getattr(link, "tty_baudrate", 115200),
        }, "can"
    if isinstance(link, CanLink):
        # 出厂默认：CYBERBEAST、Classic 1 Mbit/s、node 1。接口/通道保持不变
        # （适配器还在），只是设备侧速率和节点号回默认。
        return {
            "interface": link.interface,
            "channel": link.channel,
            "bitrate": DEFAULT_CAN_BITRATE,
            "fd": False,
            "data_bitrate": link.data_bitrate,
            "node_id": DEFAULT_CAN_NODE,
            "master_id": link.master_id,
            "timeout": link.timeout,
            "tty_baudrate": link.tty_baudrate,
        }, "can"

    if isinstance(link, FibreLink):
        io = getattr(link, "io", None)
        if isinstance(io, UsbTransport):
            return {
                "usb": True,
                "vid": io.vid,
                "pid": io.pid,
                "usb_interface": io.interface,
                "ep_out": io.ep_out,
                "ep_in": io.ep_in,
                "timeout": io.timeout,
            }, "usb"
        if isinstance(io, SerialTransport):
            # 恢复出厂把 usb_proto 改回 1（SLCAN），native CDC 不再响应 endpoint 帧。
            return {
                "port": io.ser.port,
                "baud": io.ser.baudrate,
                "timeout": io.ser.timeout,
            }, "cdc"
    return None, "unknown"


def _connect_with_retry(kwargs, what, attempts=12, delay=0.5):
    from .device import connect

    last = None
    for _ in range(max(1, attempts)):
        time.sleep(delay)
        try:
            return connect(**kwargs)
        except Exception as error:       # 设备还在复位/重新枚举
            last = error
    raise EpError("恢复出厂后重连失败（%s）：%s\n"
                  "  设备已回到出厂默认：CYBERBEAST / Classic 1 Mbit/s / node 1。\n"
                  "  USB 开发板可用 rmc --usb 复核；CAN 用 --interface/--channel 重新连接。"
                  % (what, last))


def verify_defaults(kwargs, mode, wait=3.0, log=print):
    """按给定连接参数重连并核对默认值（erase/defaults 各自检查 prefs_*）。"""
    what = kwargs.get("interface") or ("USB" if kwargs.get("usb") else
                                      (kwargs.get("port") or "CAN"))
    fresh = _connect_with_retry(kwargs, what, attempts=int(max(1.0, wait) / 0.5))
    try:
        log("已按出厂默认重连：%s" % fresh.describe())
        return _check_defaults(fresh, mode, log)
    finally:
        _close_quietly(fresh)


def _check_defaults(device, mode, log):
    """核对设备真的恢复了默认值；返回读到的字段。"""
    got = {}

    def read(name):
        if name not in device.by_name:
            return None
        try:
            value = device.read(name)
        except EpError:
            return None
        got[name] = value
        return value

    loaded = read("system.prefs_loaded")
    sequence = read("system.prefs_sequence")
    pre_calibrated = read("config.pre_calibrated")
    can_id = read("config.can_id")
    can_prot = read("config.can_prot")
    can_baud = read("config.can_baud")

    problems = []
    if mode == "erase":
        if loaded is not None and loaded:
            problems.append("system.prefs_loaded 仍为 true（配置区没有被擦掉？）")
        if sequence is not None and int(sequence) != 0:
            problems.append("system.prefs_sequence = %d，期望 0" % int(sequence))
    else:
        if loaded is not None and not loaded:
            problems.append("system.prefs_loaded 为 false（默认值没有落盘）")
        if sequence is not None and int(sequence) < 1:
            problems.append("system.prefs_sequence = %d，期望 >= 1" % int(sequence))
    if pre_calibrated:
        problems.append("config.pre_calibrated 仍为 true（标定没被清掉）")
    if can_id is not None and int(can_id) != DEFAULT_CAN_NODE:
        problems.append("config.can_id = %d，期望 %d" % (int(can_id), DEFAULT_CAN_NODE))
    if can_prot is not None and int(can_prot) != 1:
        problems.append("config.can_prot = %d，期望 1（CYBERBEAST）" % int(can_prot))
    if can_baud is not None and int(can_baud) != DEFAULT_CAN_BITRATE:
        problems.append("config.can_baud = %d，期望 %d"
                        % (int(can_baud), DEFAULT_CAN_BITRATE))

    log("回读: %s" % ", ".join("%s=%s" % (k.split(".", 1)[1], v)
                               for k, v in sorted(got.items())))
    if problems:
        raise EpError("恢复出厂后核对失败：\n  - " + "\n  - ".join(problems))
    return got


def factory_reset(device, mode="erase", wait=3.0, verify=True, log=print):
    """执行恢复出厂。

    ``mode``：``"erase"`` 删除配置区（``action.erase_config``），
    ``"defaults"`` 写默认值（``action.reset_config``）。

    ``verify`` 会关闭链路、等待重启并按出厂默认重连核对；shell 里可以关掉，
    因为 shell 有自己的连接监测。返回回读字典（未核对时为空）。
    """
    if not device.by_name:
        device.fetch_descriptor()
    action = _action_name(mode)
    if action not in device.by_name:
        if mode == "erase":
            raise EpError(
                "这个固件没有 action.erase_config（不能真删除配置区）。\n"
                "  - 升级到含该动作的固件；或\n"
                "  - 改用 `rmc factory-reset --defaults`（action.reset_config，写默认值）。")
        raise EpError("这个固件没有 action.reset_config，无法恢复出厂。")

    gate = None
    if "telemetry.gate_drive" in device.by_name:
        try:
            gate = device.read("telemetry.gate_drive")
        except EpError:
            gate = None
    if gate:
        raise EpError("门极仍在使能：先 `rmc call action.idle_mode` 停机，再恢复出厂。")

    if mode == "erase":
        log("删除配置区：擦除两页 0x0807C000/0x0807E000，然后自动重启……")
    else:
        log("恢复出厂默认值：写入一份默认配置，然后自动重启……")
    device.call(action)
    log("动作已受理（system.save_status 成功后设备会复位）")

    if not verify:
        return {}

    kwargs, kind = _factory_connection(device)
    _close_quietly(device)
    if not kwargs or kind == "cdc":
        if kind == "cdc":
            log("提示: 恢复出厂把 usb_proto 改回 1（SLCAN），native CDC 不再响应；"
                "请用 `rmc --usb` 或 CAN 复核。")
        else:
            log("提示: 无法自动重连（%s），请手动按出厂默认（CYBERBEAST / 1 Mbit/s / node 1）核对。"
                % kind)
        return {}

    got = verify_defaults(kwargs, mode, wait=wait, log=log)
    log("完成。标定已清空：重新 `rmc call action.calibrate`，完成后 `rmc call action.save`。")
    return got


def raw_factory_reset(protocol, bus_kwargs, mode="erase", wait=3.0, verify=True,
                      log=print):
    """LEGACY / CANopen 的恢复出厂（只走 CAN，不需要 endpoint 描述符）。

    发完命令后设备会重启并回到出厂默认（CYBERBEAST / 1 Mbit/s / node 1）；
    默认会按这套参数重连核对 `prefs_loaded` / `prefs_sequence`。
    """
    from .transport.can import PyCanBus, SlcanBus, guess_can_channel

    if protocol not in ("legacy", "canopen"):
        raise EpError("raw_factory_reset 只处理 legacy/canopen（收到 %r）" % (protocol,))
    if bus_kwargs.get("port") or bus_kwargs.get("usb"):
        raise EpError("--protocol %s 只走 CAN：去掉 --port/--usb" % protocol)
    if bus_kwargs.get("fd"):
        raise EpError("--protocol %s 只支持 Classic（去掉 --fd）" % protocol)

    interface = bus_kwargs.get("interface") or "slcan"
    channel = bus_kwargs.get("channel") or guess_can_channel(interface)
    bitrate = int(bus_kwargs.get("bitrate") or DEFAULT_CAN_BITRATE)
    data_bitrate = int(bus_kwargs.get("data_bitrate") or 5000000)
    tty_baudrate = int(bus_kwargs.get("tty_baudrate") or 115200)
    node = int(bus_kwargs.get("node_id") or DEFAULT_CAN_NODE)
    timeout = float(bus_kwargs.get("timeout") or 1.0)
    if not 1 <= node <= 127:
        raise EpError("--can-id 必须在 1..127（LEGACY/CANopen 节点号），收到 %d" % node)

    if interface == "slcan":
        bus = SlcanBus(channel, bitrate, False, data_bitrate, tty_baudrate)
    else:
        bus = PyCanBus(interface, channel, bitrate, False, data_bitrate)
    try:
        if protocol == "legacy":
            from . import legacy
            log("LEGACY 节点 %d：先回菜单并确认门极关闭……" % node)
            legacy.factory_reset(bus, node, mode)
        else:
            from . import canopen
            log("CANopen 节点 %d：先确认/执行失能……" % node)
            canopen.factory_reset(bus, node, mode, timeout=max(timeout, 0.5), log=log)
    finally:
        _close_quietly(bus)

    log("动作已发出；设备约 0.5 s 后重启")
    if not verify:
        return {}

    defaults = {
        "interface": interface,
        "channel": channel,
        "bitrate": DEFAULT_CAN_BITRATE,
        "fd": False,
        "data_bitrate": data_bitrate,
        "node_id": DEFAULT_CAN_NODE,
        "master_id": bus_kwargs.get("master_id", 0xFE),
        "timeout": timeout,
        "tty_baudrate": tty_baudrate,
    }
    got = verify_defaults(defaults, mode, wait=wait, log=log)
    log("完成。标定已清空：重新 `rmc call action.calibrate`，完成后 `rmc call action.save`。")
    return got


__all__ = ["factory_reset", "raw_factory_reset", "verify_defaults",
           "ACTION_DEFAULTS", "ACTION_ERASE"]
