"""rmc 交互式 shell；每台设备按首次发现顺序命名为 m0、m1、……。"""

import json
import re
import threading
import time

from . import ops, ota
from .device import Device, connect as open_device
from .discovery import discover_devices
from .errors import EpError
from .format import format_value as _fmt, print_restore, print_tree
from .protocol import DEFAULT_CAN_BITRATE, DEFAULT_CAN_INTERFACE
from .transport.can import CanBusManager
from .version import __version__


_RESET = "\x1b[0m"
_GREEN = "\x1b[32m"
_CYAN = "\x1b[36m"
_YELLOW = "\x1b[33m"


def _is_benign_secondary_error(error, session):
    """已连上一台设备时，CDC/USB 的二次探测失败通常不代表链路有问题。"""
    if not session.snapshot():
        return False
    text = error.lower()
    if error.startswith("CDC ") and (
            "超时" in error or "timeout" in text
            or "permissionerror" in text or "拒绝访问" in error):
        return True
    if error.startswith("USB vendor") and not getattr(session, "explicit_usb", False):
        return True
    return False


def _visible_discovery_errors(session, errors):
    if session.verbose or not session.snapshot():
        return list(errors)
    return [e for e in errors if not _is_benign_secondary_error(e, session)]


def _short_discovery_error(error):
    text = error.lower()
    if error.startswith("CDC "):
        port = error.split(":", 1)[0]
        if "超时" in error or "timeout" in text:
            return port + " 无响应"
        if "permissionerror" in text or "拒绝访问" in error:
            return port + " 被占用"
    if error.startswith("USB vendor"):
        return "USB vendor 接口不可用"
    return error.splitlines()[0]


def _print_discovery_errors(session, errors, prefix):
    visible = _visible_discovery_errors(session, errors)
    if not visible:
        return
    if session.verbose or not session.snapshot():
        for error in visible:
            print(_paint(prefix + error, _YELLOW))
        return
    short = []
    for error in visible:
        text = _short_discovery_error(error)
        if text not in short:
            short.append(text)
    print(_paint("其他发现尝试: " + "；".join(short)
                 + "（不影响已连接设备；详情用 rmc -v）", _CYAN))

HELP_TEXT = """\
可用对象/函数：
  m0, m1, ...           每台设备的参数树（m0.<TAB> 补全）
  connect(...)          再连接一台设备；按 serial_number + can_id 去重并恢复原名称
  disconnect("m0")      断开设备；重新连接后原名称不变
  devices()             列出已连接设备、序列号、硬件与固件版本
  help()                显示本帮助
  info(device=None)     传输/固件/描述符信息；默认最近连接的设备
  tree(device=None)     打印参数树
  dump(device=None)     读取所有可读参数
  watch(...)            周期读取参数；例如 watch("m0.telemetry.i_q", rate=20)
  scan(seconds=2)       只听 CAN 总线，列出节点与消息
  probe(seconds=2)      链路诊断（监听 + 读描述符）
  backup(file=None)     persist 参数导出 JSON
  restore(file, ...)    回写 JSON（默认 dry-run）
  save(device=None)     调用 action.save（写 flash）
  factory_reset(device=None, defaults=False, yes=False)
                        恢复出厂并重启；默认删除配置区，defaults=True 只写默认值（不可逆，需 yes=True）
  flash("build/x.bin")  CAN OTA 升级（进 bootloader → 擦/写/校验 → 跳回 App）
  flash("build/x.bin", enter=False, wait=60)   设备已停在 bootloader / 变砖恢复
  erase_config(yes=True)  恢复出厂：擦两页配置（参数/零点/标定）→ 跳回 App
  erase_config(yes=True, enter=False, wait=60)  App 连不上 / 设备已在 bootloader
  plot("m0.telemetry.position", window=10)  实时曲线（需 matplotlib）

示例：
  m0.config.i_max
  m1.config.i_max = 3.5
  m0.action.save()
  watch("m0.telemetry.position", rate=20)
  connect(node_id=2, channel="COM4")
"""


class ShellSession:
    """管理多条设备连接，并按固件 serial_number 保持会话内名称稳定。"""

    def __init__(self, device=None, connect_kwargs=None, can_manager=None):
        self.connect_kwargs = dict(connect_kwargs or {})
        self.can_manager = can_manager or CanBusManager()
        self._lock = threading.RLock()
        self.devices = {}
        self._identity_names = {}
        self._serial_names = {}
        self._next_index = 0
        self._selected_name = None
        self.discovery_errors = []
        self.discovery_options = {
            "include_can": True,
            "include_usb": True,
            "cdc": True,
            "vendor": True,
        }
        self.verbose = False
        self.explicit_port = False
        self.explicit_usb = False
        if device is not None:
            self.register(device)

    @property
    def device(self):
        """兼容单设备调用方；默认使用最近选择的在线设备。"""
        with self._lock:
            if self._selected_name in self.devices:
                return self.devices[self._selected_name]
            return next(iter(self.devices.values()), None)

    @staticmethod
    def _is_can(device):
        return bool(getattr(device.link, "is_can", False))

    def _merge_by_serial(self, device, serial_number, can_id):
        """同一台电机的 CAN/USB 两条链路仍按 UID + CAN ID 合并。

        只在“同 UID 已连接设备恰好一台，且传输类型不同”时合并，同时要求
        CAN ID 不冲突（读不到 CAN ID 时才退回只看 UID）。两条 CAN 节点报
        告相同 UID 时不能合并，否则多轴会少一台。
        """
        if serial_number is None:
            return None
        matches = []
        for name, existing in self.devices.items():
            if existing.read_serial_number() != serial_number:
                continue
            other_can = existing.can_node_id()
            if can_id is not None and other_can is not None and other_can != can_id:
                continue
            matches.append((name, existing))
        if len(matches) != 1:
            return None
        name, existing = matches[0]
        if self._is_can(existing) == self._is_can(device):
            return None
        return name, existing

    def _remember_serial(self, serial_number, can_id, name):
        if serial_number is not None:
            self._serial_names.setdefault((serial_number, can_id), set()).add(name)

    def _reuse_serial_name(self, serial_number, can_id):
        """已断开设备复用名称。

        CAN ID 已知时只接受精确的 serial+can_id，避免两个不同节点的 UID
        重复时互相复用名称；CAN ID 未知（例如 USB 侧读不到 ``config.can_id``）
        时才退回按 UID 的唯一候选。
        """
        if serial_number is None:
            return None
        exact = self._serial_names.get((serial_number, can_id), ())
        if len(exact) == 1:
            return next(iter(exact))
        if can_id is not None:
            return None
        names = set()
        for (serial, _can_id), entries in self._serial_names.items():
            if serial == serial_number:
                names.update(entries)
        return next(iter(names)) if len(names) == 1 else None

    def _forget_name_keys(self, name):
        """名称复用到新身份前，清掉该名称下所有已断开的旧身份键。"""
        for old_key, old_name in list(self._identity_names.items()):
            if old_name == name:
                self._identity_names.pop(old_key, None)

    def register(self, device):
        with self._lock:
            key = device.identity_key()
            serial_number = device.read_serial_number()
            can_id = device.can_node_id()
            name = self._identity_names.get(key)
            if name is not None and name in self.devices:
                existing = self.devices[name]
                if existing is not device:
                    try:
                        device.close()
                    except Exception:
                        pass
                    self._selected_name = name
                    return name, existing, False
            if name is None:
                merged = self._merge_by_serial(device, serial_number, can_id)
                if merged is not None:
                    name, existing = merged
                    self._identity_names[key] = name
                    self._remember_serial(serial_number, can_id, name)
                    if existing is not device:
                        try:
                            device.close()
                        except Exception:
                            pass
                    self._selected_name = name
                    return name, existing, False
                # 同一 serial + can_id 的旧名称只有一个且已断开：跨传输重连仍复用 mN
                candidate = self._reuse_serial_name(serial_number, can_id)
                if candidate is not None and candidate not in self.devices:
                    self._forget_name_keys(candidate)
                    name = candidate
                    self._identity_names[key] = name
                if name is None:
                    name = "m%d" % self._next_index
                    self._next_index += 1
                    self._identity_names[key] = name
            self.devices[name] = device
            self._remember_serial(serial_number, can_id, name)
            self._selected_name = name
            return name, device, True

    def snapshot(self):
        with self._lock:
            return list(self.devices.items())

    def is_current(self, name, device):
        with self._lock:
            return self.devices.get(name) is device

    def connect(self, **kwargs):
        with self._lock:
            return self._connect_locked(**kwargs)

    def _connect_locked(self, **kwargs):
        params = dict(self.connect_kwargs)
        if any(key in kwargs for key in ("port", "usb", "interface")):
            for key in ("port", "usb", "interface", "channel"):
                params.pop(key, None)
        params.update(kwargs)
        if not params.get("port") and not params.get("usb"):
            can_args = {
                "interface": params.get("interface"),
                "channel": params.get("channel"),
                "bitrate": params.get("bitrate"),
                "fd": params.get("fd"),
                "data_bitrate": params.get("data_bitrate"),
                "node_id": params.get("node_id"),
                "master_id": params.get("master_id"),
                "timeout": params.get("timeout"),
                "tty_baudrate": params.get("tty_baudrate"),
                "protocol": params.get("protocol", "cyberbeast"),
            }
            can_args = {key: value for key, value in can_args.items()
                        if value is not None}
            device = Device(link=self.can_manager.link(**can_args))
            try:
                device.fetch_descriptor()
            except Exception:
                device.close()
                raise
        else:
            device = open_device(**params)
        return self.register(device)

    def disconnect(self, name):
        with self._lock:
            device = self.devices.pop(name, None)
            if device is None:
                raise EpError("设备 %s 当前未连接" % name)
            try:
                device.close()
            finally:
                if self._selected_name == name:
                    self._selected_name = next(iter(self.devices), None)
            return device

    def close(self):
        devices, self.devices = self.devices, {}
        for device in devices.values():
            try:
                device.close()
            except Exception:
                pass
        self.can_manager.close()

    def select(self, target=None):
        if isinstance(target, Device):
            return target
        if hasattr(target, "_device"):
            return target._device
        with self._lock:
            name = target or self._selected_name
            if name is None:
                raise EpError("还没有连接设备：先运行 connect(...)")
            if name not in self.devices:
                raise EpError("设备 %s 当前未连接：先运行 connect(...) 或 devices()" % name)
            self._selected_name = name
            return self.devices[name]


def _paint(text, color):
    return "%s%s%s" % (color, text, _RESET)


def _firmware_string(info):
    major = info.get("fw_version_major")
    minor = info.get("fw_version_minor")
    if major is None or minor is None:
        return "unknown"
    revision = info.get("fw_version_revision")
    version = "%d.%d" % (int(major), int(minor))
    # LEGACY 的 CAN_VAR_VERSION 只有 major + 0.01*minor；没有 revision 时
    # 不要伪造成 0，明确显示 1.1.x。
    version += ".x" if revision is None else ".%d" % int(revision)
    unreleased = info.get("fw_version_unreleased")
    if unreleased is not None:
        version += "." + str(int(unreleased))
    return version


def _hardware_string(info):
    parts = [info.get("hw_version_" + key)
             for key in ("major", "minor", "variant")]
    if any(part is None for part in parts):
        return "unknown"
    return ".".join(str(int(part)) for part in parts)


def print_device_status(name, device, duplicate=False):
    info = device.info()
    serial = info.get("serial_number", "unknown")
    serial_text = (_paint(serial, _CYAN) if serial != "unknown"
                   else _paint("unknown", _YELLOW))
    can_id = info.get("can_id", "unknown")
    can_id_text = (_paint(str(can_id), _CYAN) if can_id != "unknown"
                   else _paint("unknown", _YELLOW))
    prefix = "已发现" if duplicate else "已连接"
    print("%s %s | serial=%s | can_id=%s | fw=%s | hw=%s | %s | %d endpoints | CRC 0x%04X"
          % (_paint("✓ " + prefix, _GREEN), name, serial_text, can_id_text,
             _firmware_string(info), _hardware_string(info), device.describe(),
             len(device.descriptor), device.json_crc))


def print_banner(session):
    print("rmc %s — robot_mc endpoint tool (protocol 2)" % __version__)
    devices = session.snapshot()
    if devices:
        for name, device in devices:
            print_device_status(name, device)
        print("m0.<TAB> 补全；输入 help() 查看用法，exit 退出。")
    else:
        print("未连接设备。可用 connect(...) 手动连接，或先检查 CAN/USB 设备。")
        print("输入 help() 查看用法，exit 退出。")
    _print_discovery_errors(session, session.discovery_errors,
                            "发现设备时遇到问题: ")


class _NoDevice:
    def __init__(self, name):
        self._name = name

    def __getattr__(self, attr):
        if attr.startswith("_"):
            raise AttributeError(attr)
        raise EpError("设备 %s 当前未连接：先运行 connect(...) 或 devices()" % self._name)

    def __repr__(self):
        return "<%s 未连接>" % self._name

    def __dir__(self):
        return []


def _watch_names(session, names, default_device=None):
    if not names:
        raise EpError("watch 需要至少一个参数名，例如 watch(\"m0.telemetry.i_q\", rate=20)")
    device = None
    paths = []
    for name in names:
        if hasattr(name, "_device"):
            current = name._device
            path = name.path
        else:
            text = str(name)
            match = re.match(r"^(m\d+)\.(.+)$", text)
            if match:
                current = session.select(match.group(1))
                path = match.group(2)
            else:
                current = session.select(default_device)
                path = text[4:] if text.startswith("dev.") else text
        if device is not None and current is not device:
            raise EpError("一次 watch/plot 只能读取同一台设备")
        device = current
        paths.append(path)
    return device, paths


def build_namespace(session, live_ns):
    """构造 shell 全局名；连接新设备时把 mN 写入实时 IPython namespace。"""

    def connect(**kwargs):
        name, device, added = session.connect(**kwargs)
        live_ns()[name] = device.root
        print_device_status(name, device, duplicate=not added)
        return device.root

    def disconnect(name):
        if hasattr(name, "_device"):
            name = next((candidate for candidate, device in session.devices.items()
                         if device is name._device), None)
        if not isinstance(name, str) or name is None:
            name = getattr(name, "__name__", str(name))
        session.disconnect(name)
        live_ns()[name] = _NoDevice(name)
        print("%s 已断开；名称保留，重连后仍使用该名称。" % name)

    def list_devices():
        devices = session.snapshot()
        if not devices:
            print("当前没有在线设备。")
        for name, device in devices:
            print_device_status(name, device)
        return dict(devices)

    def tree(target=None):
        print_tree(session.select(target))

    def dump(target=None):
        device = session.select(target)
        for ep in device.endpoints:
            if ep["type"] in ("void", "function") or ep["access"] not in ("r", "rw"):
                continue
            try:
                print("%-36s %s" % (ep["name"], _fmt(device.read(ep["name"]))))
            except EpError as error:
                print("%-36s <错误: %s>" % (ep["name"], error))

    def info(target=None):
        for key, value in session.select(target).info().items():
            print("  %-24s %s" % (key, value))

    def watch(*names, rate=10.0, count=None):
        device, paths = _watch_names(session, names)
        ops.monitor(device, paths, rate=rate, count=count)

    def scan(seconds=2.0, **kwargs):
        params = dict(session.connect_kwargs)
        params.update(kwargs)
        params.pop("port", None)
        params.pop("usb", None)
        protocol = params.get("protocol", "cyberbeast")
        can_args = {
            "interface": params.get("interface"),
            "channel": params.get("channel"),
            "bitrate": params.get("bitrate"),
            "fd": params.get("fd"),
            "data_bitrate": params.get("data_bitrate"),
            "node_id": params.get("node_id"),
            "master_id": params.get("master_id"),
            "timeout": params.get("timeout"),
            "tty_baudrate": params.get("tty_baudrate"),
            "protocol": protocol,
        }
        can_args = {key: value for key, value in can_args.items()
                    if value is not None}
        link = session.can_manager.link(**can_args)
        if protocol == "legacy":
            from .legacy import probe
            version = probe(link.bus, can_args.get("node_id", 1),
                            timeout=min(0.5, seconds))
            by_source = ({can_args.get("node_id", 1): {"version": version}}
                         if version is not None else {})
        else:
            counts = link.sniff(seconds)
            by_source = {}
            for (source, msgtype), count in counts.items():
                by_source.setdefault(source, {})[msgtype] = count
        ops.print_scan(by_source, params.get("node_id"), protocol=protocol)

    def probe(seconds=2.0, device=None):
        return ops.probe(session.select(device), seconds=seconds)

    def backup(file=None, device=None):
        data = session.select(device).backup()
        if file:
            with open(file, "w", encoding="utf-8") as handle:
                json.dump(data, handle, indent=2, ensure_ascii=False)
            print("已写入 %s（%d 项）" % (file, len(data["values"])))
            return None
        print("persist 参数 %d 项（未保存；backup(\"file.json\") 可写文件）"
              % len(data["values"]))
        return data

    def restore(file, yes=False, save=False, device=None):
        with open(file, "r", encoding="utf-8") as handle:
            data = json.load(handle)
        selected = session.select(device)
        results = selected.restore(data, dry_run=not yes)
        changed = print_restore(results)
        if yes and save and changed:
            if selected.save():
                print("已调用 action.save。")
            else:
                print("固件没有 action.save。")
        elif not yes:
            print("dry-run：加 yes=True 才会写入；再加 save=True 写 flash。")

    def save(device=None):
        if not session.select(device).save():
            print("固件没有 action.save。")

    def factory_reset(device=None, defaults=False, yes=False):
        from .reset import factory_reset as do_reset

        target = session.select(device)
        mode = "defaults" if defaults else "erase"
        what = ("写出厂默认值（action.reset_config）" if defaults
                else "删除两页配置区（action.erase_config）")
        if not yes:
            print("恢复出厂会%s，随后设备自动重启；参数/零点/标定全部回到默认值。"
                  % what)
            print("确认后调用 factory_reset(yes=True)。")
            return None
        do_reset(target, mode=mode, verify=False)
        # 恢复出厂后 can_prot 回到 CYBERBEAST；shell 的自动发现也要跟着换回来。
        session.connect_kwargs["protocol"] = "cyberbeast"
        print("已受理；设备约 0.5 s 后重启。重连后按出厂默认"
              "（CYBERBEAST / 1 Mbit/s / node 1）核对，并重新标定。")
        return None

    def flash(firmware, device=None, wait=None, verify=True, go_addr=None,
              enter=True, interface=None, channel=None, tty_baudrate=None,
              **kwargs):
        """CAN OTA：进 bootloader → 擦/写/校验 → 跳回 App。

        会先停掉后台发现、断开所有设备并关掉共享 CAN 总线（bootloader 固定
        500 kbit/s，同一个适配器不能同时按 App 速率开着），升级完自动恢复。
        设备已经停在 bootloader（上次升级失败/变砖）时用
        ``flash(fw, enter=False, wait=60)``，或命令行 ``rmc recover``。
        """
        target = session.select(device) if (device is not None or session.device) else None
        if target is not None:
            link = target.link
            if not getattr(link, "is_can", False):
                raise EpError("flash 只走 CAN：OpenBootloader 只有 CAN 通道")
            if interface is not None and interface != link.interface:
                raise EpError("当前设备在 --interface %s 上：先 disconnect/connect 换通道，"
                              "或去掉 interface=" % link.interface)
            if channel is not None and channel != link.channel:
                raise EpError("当前设备在 %s 上：先 disconnect/connect 换通道，"
                              "或去掉 channel=" % link.channel)
            interface = link.interface
            channel = link.channel
            tty_baudrate = tty_baudrate or getattr(link, "tty_baudrate", 115200)
            app_bitrate = link.bitrate
        else:
            interface = (interface or session.connect_kwargs.get("interface")
                         or DEFAULT_CAN_INTERFACE)
            channel = channel or session.connect_kwargs.get("channel")
            tty_baudrate = (tty_baudrate
                            or session.connect_kwargs.get("tty_baudrate", 115200))
            app_bitrate = session.connect_kwargs.get("bitrate", DEFAULT_CAN_BITRATE)
        if enter and target is None:
            raise EpError("没有已连接设备：用 flash(..., enter=False) 刷已经在 "
                          "bootloader 里的板子，或命令行 rmc flash")
        if interface == "socketcan" and enter \
                and app_bitrate != ota.BOOTLOADER_BITRATE:
            raise EpError("socketcan 的速率只能由内核设置（bootloader 固定 500 kbit/s）："
                          "先在 shell 外分两步\n"
                          "  1) rmc --interface socketcan --channel %s call "
                          "action.enter_bootloader_mode\n"
                          "  2) sudo ip link set %s down && sudo ip link set %s up "
                          "type can bitrate 500000\n"
                          "再回到 shell：flash(..., enter=False)"
                          % (channel, channel, channel))
        if go_addr is None:
            jump = ota.APP_BASE
        else:
            jump = None if go_addr == 0 else go_addr
        monitor = getattr(session, "monitor", None)
        if monitor is not None:
            monitor.stop()
        try:
            if enter:
                try:
                    ota.enter_bootloader(target, log=print)
                except EpError as error:
                    print("进入 bootloader 失败：%s" % error)
                    print("如果设备已经停在 bootloader（上次升级失败/变砖）："
                          "flash(%r, enter=False, wait=60)" % firmware)
                    raise
            for name in [name for name, _device in session.snapshot()]:
                session.disconnect(name)
                live_ns()[name] = _NoDevice(name)
            session.can_manager.close()
            if enter:
                time.sleep(ota.RESET_SETTLE)
            if wait is None:
                wait = 0.0 if enter else ota.RECOVERY_WAIT
            if interface == "slcan":
                # USB-CDC 的 SLCAN 口在 App 复位后会重新枚举：等 COM 回来
                # 并直接完成 SYNC，而不是只尝试打开一次。
                seconds = wait if (wait and wait > 0) else (5.0 if enter else 0.0)
                bus, channel = ota.open_bootloader_bus_wait(
                    interface, channel, tty_baudrate, seconds,
                    timeout=0.5, log=print)
                wait = 0.0
            else:
                bus = ota.open_bootloader_bus(interface, channel, tty_baudrate,
                                              log=print)
            try:
                if wait and not ota.wait_for_sync(bus, wait, log=print):
                    raise EpError("在 %.0f s 内没有收到 SYNC ACK：确认设备停在 "
                                  "bootloader、通道正确" % wait)
                return ota.upgrade(firmware, bus=bus, verify=verify,
                                   go_addr=jump, log=print, **kwargs)
            finally:
                bus.close()
        finally:
            if monitor is not None:
                monitor.start()

    def erase_config(device=None, wait=None, verify=True, go_addr=None,
                     enter=True, interface=None, channel=None,
                     tty_baudrate=None, erase_timeout=120.0, yes=False):
        """恢复出厂：擦两页配置（参数/零点/标定）→ 跳回 App。

        App 连不上（起不来/停在 bootloader）时用
        ``erase_config(yes=True, enter=False, wait=60)``。会先停掉后台发现、
        断开所有设备并关掉共享 CAN 总线（bootloader 固定 500 kbit/s）。
        """
        if not yes:
            raise EpError("这是不可逆操作：擦两页配置（0x0807C000/0x0807E000），"
                          "参数/零点/标定全部回到默认值。确认后加 yes=True 再执行")
        target = session.select(device) if (device is not None or session.device) else None
        if target is not None:
            link = target.link
            if not getattr(link, "is_can", False):
                raise EpError("erase_config 只走 CAN：OpenBootloader 只有 CAN 通道")
            if interface is not None and interface != link.interface:
                raise EpError("当前设备在 --interface %s 上：先 disconnect/connect 换通道，"
                              "或去掉 interface=" % link.interface)
            if channel is not None and channel != link.channel:
                raise EpError("当前设备在 %s 上：先 disconnect/connect 换通道，"
                              "或去掉 channel=" % link.channel)
            interface = link.interface
            channel = link.channel
            tty_baudrate = tty_baudrate or getattr(link, "tty_baudrate", 115200)
            app_bitrate = link.bitrate
        else:
            interface = (interface or session.connect_kwargs.get("interface")
                         or DEFAULT_CAN_INTERFACE)
            channel = channel or session.connect_kwargs.get("channel")
            tty_baudrate = (tty_baudrate
                            or session.connect_kwargs.get("tty_baudrate", 115200))
            app_bitrate = session.connect_kwargs.get("bitrate", DEFAULT_CAN_BITRATE)
        if enter and target is None:
            raise EpError("没有已连接设备：设备已在 bootloader 时用 "
                          "erase_config(enter=False, wait=60)")
        if interface == "socketcan" and enter \
                and app_bitrate != ota.BOOTLOADER_BITRATE:
            raise EpError("socketcan 的速率只能由内核设置（bootloader 固定 500 kbit/s）："
                          "先在 shell 外分两步\n"
                          "  1) rmc --interface socketcan --channel %s call "
                          "action.enter_bootloader_mode\n"
                          "  2) sudo ip link set %s down && sudo ip link set %s up "
                          "type can bitrate 500000\n"
                          "再回到 shell：erase_config(yes=True, enter=False)"
                          % (channel, channel, channel))
        if go_addr is None:
            jump = ota.APP_BASE
        else:
            jump = None if go_addr == 0 else go_addr
        monitor = getattr(session, "monitor", None)
        if monitor is not None:
            monitor.stop()
        try:
            if enter:
                ota.enter_bootloader(target, log=print)
            for name in [name for name, _device in session.snapshot()]:
                session.disconnect(name)
                live_ns()[name] = _NoDevice(name)
            session.can_manager.close()
            if enter:
                time.sleep(ota.RESET_SETTLE)
            given_wait = wait
            if wait is None:
                wait = 0.0 if enter else ota.RECOVERY_WAIT
            if interface == "slcan":
                seconds = given_wait if given_wait is not None else (5.0 if enter else wait)
                bus, channel = ota.open_bootloader_bus_wait(
                    interface, channel, tty_baudrate, seconds,
                    timeout=0.5, log=print)
                wait = 0.0
            else:
                bus = ota.open_bootloader_bus(interface, channel, tty_baudrate,
                                              log=print)
            try:
                if wait and not ota.wait_for_sync(bus, wait, log=print):
                    raise EpError("在 %.0f s 内没有收到 SYNC ACK：确认设备停在 "
                                  "bootloader、通道正确" % wait)
                return ota.erase_config_pages(bus, verify=verify,
                                              erase_timeout=erase_timeout,
                                              go_addr=jump, log=print)
            finally:
                bus.close()
        finally:
            if monitor is not None:
                monitor.start()

    def plot(*names, device=None, **kwargs):
        from . import liveplot
        if names:
            selected, paths = _watch_names(session, names, default_device=device)
        else:
            selected, paths = session.select(device), []
        if not paths:
            raise EpError("plot 需要参数名，例如 plot(\"m0.telemetry.position\")")
        liveplot.run(selected, paths, **kwargs)

    def help_():
        print(HELP_TEXT)

    namespace = {
        "connect": connect,
        "disconnect": disconnect,
        "devices": list_devices,
        "help": help_,
        "info": info,
        "tree": tree,
        "dump": dump,
        "watch": watch,
        "monitor": watch,
        "scan": scan,
        "probe": probe,
        "backup": backup,
        "restore": restore,
        "save": save,
        "factory_reset": factory_reset,
        "flash": flash,
        "erase_config": erase_config,
        "plot": plot,
        "rmc": __import__("rmc"),
    }
    for name, device in session.snapshot():
        try:
            namespace[name] = device.root
        except EpError:
            namespace[name] = _NoDevice(name)
    return namespace


class ConnectionMonitor:
    """后台探测已连接设备，并发现新出现的 CAN/USB 设备。"""

    def __init__(self, session, namespace, interval=1.0):
        self.session = session
        self.namespace = namespace
        self.interval = interval
        self._stop = threading.Event()
        self._thread = None
        self._failures = {}
        self._reported_errors = set()

    def seed_reported(self, errors):
        """把 banner 已经处理过的发现错误标记为已报告，避免启动后重复打印。"""
        self._reported_errors.update(errors)

    @staticmethod
    def _probe(device):
        names = device.by_name
        if "system.fw_version_major" in names:
            device.read("system.fw_version_major")
            return
        if "system.serial_number" in names:
            device.read("system.serial_number")
            return
        for endpoint in device.endpoints:
            if endpoint.get("type") not in ("void", "function") \
                    and endpoint.get("access") in ("r", "rw"):
                device.read(endpoint["name"])
                return
        device.link.fetch_descriptor()

    def poll_once(self):
        snapshot = self.session.snapshot()
        active_names = {name for name, _device in snapshot}
        for name in list(self._failures):
            if name not in active_names:
                self._failures.pop(name, None)
        for name, device in snapshot:
            try:
                self._probe(device)
            except (EpError, OSError) as error:
                failures = self._failures.get(name, 0) + 1
                self._failures[name] = failures
                if failures >= 2 and self.session.is_current(name, device):
                    self.session.disconnect(name)
                    self.namespace()[name] = _NoDevice(name)
                    self._failures.pop(name, None)
                    print("%s 传输已断开：%s" % (name, error), flush=True)
                    if getattr(device.link, "is_can", False) and not any(
                            getattr(other.link, "is_can", False)
                            for _other_name, other in self.session.snapshot()):
                        self.session.can_manager.close()
            else:
                self._failures.pop(name, None)

        devices = self.session.snapshot()
        exclude_transports = {device.describe() for _name, device in devices}
        exclude_nodes = {
            device.link.node_id for _name, device in devices
            if getattr(device.link, "is_can", False)
        }
        options = dict(self.session.discovery_options)
        options.update({
            "port": None,
            "seconds": 0.25,
            "can_manager": self.session.can_manager,
            "exclude_transports": exclude_transports,
            "exclude_nodes": exclude_nodes,
            "include_configured_node": False,
        })
        # 已经有一条 CAN 连接时，周期性地再探 CDC/vendor 只会产生噪声
        # （SLCAN 模式 CDC 不响应、vendor 需要 WinUSB），默认不再扫 USB。
        if (not self.session.explicit_port and not self.session.explicit_usb
                and any(getattr(device.link, "is_can", False)
                        for _name, device in devices)):
            options["include_usb"] = False
        found, errors = discover_devices(self.session.connect_kwargs, **options)
        visible = _visible_discovery_errors(self.session, errors)
        new_errors = [e for e in visible if e not in self._reported_errors]
        self._reported_errors.update(new_errors)
        _print_discovery_errors(self.session, new_errors, "设备扫描提示: ")
        for error in errors:
            if error.startswith("CAN:") and not any(
                    getattr(device.link, "is_can", False)
                    for _name, device in self.session.snapshot()):
                self.session.can_manager.close()
        for device in found:
            try:
                name, registered, added = self.session.register(device)
            except (EpError, OSError) as error:
                try:
                    device.close()
                except (EpError, OSError):
                    pass
                message = "新设备连接失败: %s" % error
                if message not in self._reported_errors:
                    self._reported_errors.add(message)
                    print(_paint(message, _YELLOW), flush=True)
                continue
            if added:
                try:
                    self.namespace()[name] = registered.root
                    print_device_status(name, registered)
                except (EpError, OSError) as error:
                    self.session.disconnect(name)
                    self.namespace()[name] = _NoDevice(name)
                    message = "新设备连接失败: %s" % error
                    if message not in self._reported_errors:
                        self._reported_errors.add(message)
                        print(_paint(message, _YELLOW), flush=True)

    def start(self):
        if self._thread is not None:
            return
        self._stop.clear()      # stop() 之后可以再 start()（flash 期间暂停用）
        self._thread = threading.Thread(target=self._run, name="rmc-connection-monitor",
                                        daemon=True)
        self._thread.start()

    def stop(self):
        self._stop.set()
        if self._thread is not None:
            self._thread.join()
            self._thread = None

    def _run(self):
        while not self._stop.is_set():
            self.poll_once()
            self._stop.wait(self.interval)


def launch_shell(session, close_on_exit=True):
    """进入 IPython 交互 shell（IPython 是 rmc 的必需依赖）。"""
    try:
        import colorama
        colorama.just_fix_windows_console()
        from IPython.terminal.embed import InteractiveShellEmbed
    except ImportError as error:
        raise EpError("交互 shell 需要 IPython 和 colorama：pip install ipython colorama (%s)"
                      % error)

    console = InteractiveShellEmbed.instance(banner1="")
    namespace = build_namespace(session, lambda: console.user_ns)
    print_banner(session)
    monitor = ConnectionMonitor(session, lambda: console.user_ns)
    session.monitor = monitor        # shell 的 flash() 要能暂停/恢复后台发现
    monitor.seed_reported(session.discovery_errors)
    monitor.start()
    try:
        console(local_ns=namespace, global_ns=namespace)
    except SystemExit:
        pass
    finally:
        monitor.stop()
        if close_on_exit:
            session.close()
