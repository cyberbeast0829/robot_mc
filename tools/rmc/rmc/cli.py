"""rmc 命令行入口。

用法（连接选项可以写在子命令前面或后面）：
  rmc                                              # 交互 shell
  rmc tree | dump | descriptor
  rmc get config.i_max
  rmc set config.i_max 3.5
  rmc call action.save
  rmc monitor telemetry.i_q telemetry.position --rate 100
  rmc scan | probe
  rmc backup cfg.json | restore cfg.json [--yes] [--save]
  rmc factory-reset --yes            # 恢复出厂：删除配置区（擦两页）+ 重启
  rmc factory-reset --defaults --yes # 恢复出厂：写默认值（不擦配置页）
  rmc liveplotter telemetry.position --window 10
  rmc flash build/robot_mc.bin      # CAN OTA（进 OpenBootloader → 擦/写/校验 → 跳回 App）
  rmc recover build/robot_mc.bin    # 变砖恢复：持续发 SYNC 抓握手窗口再刷机
  rmc erase-config --yes            # 恢复出厂：擦两页配置（App 连不上也可，走 bootloader）

连接选项：
  CAN（默认，出货板）：--interface slcan|pcan|socketcan|gs_usb|… --channel COM3
  开发板：--port COM7（CDC）或 --usb（vendor interface）
"""

import argparse
import json
import sys
import time

from . import ops, ota
from .device import connect
from .discovery import discover_devices
from .errors import EpError
from .format import format_value, print_restore, print_tree
from .protocol import (
    DEFAULT_CAN_BITRATE, DEFAULT_CAN_DATA_BITRATE, DEFAULT_CAN_INTERFACE,
    DEFAULT_CAN_MASTER_ID, DEFAULT_CAN_NODE_ID, DEFAULT_EP_IN, DEFAULT_EP_OUT,
    DEFAULT_PID, DEFAULT_USB_INTERFACE, DEFAULT_VID, PROTOCOL_VERSION,
)
from .version import __version__
from .transport.can import CanBusManager


def _add_connection_args(parser, suppress=False):
    """suppress=True 给 subparser 用：没写的选项不要覆盖主 parser 的值。"""
    default = argparse.SUPPRESS if suppress else None
    parser.add_argument("--can", action="store_true", default=argparse.SUPPRESS
                        if suppress else False,
                        help="走 CAN 的 CYBERBEAST SDO（默认；仅为兼容 mc_ep.py）")
    parser.add_argument("--port", default=default,
                        help="CDC 串口（开发/台架板），例如 COM7 或 /dev/ttyACM0")
    parser.add_argument("--usb", action="store_true",
                        default=argparse.SUPPRESS if suppress else False,
                        help="vendor interface 的 bulk 端点（开发/台架板）")
    parser.add_argument("--vid", type=lambda s: int(s, 0),
                        default=DEFAULT_VID if not suppress else argparse.SUPPRESS,
                        help="USB VID（默认 0x%04X）" % DEFAULT_VID)
    parser.add_argument("--pid", type=lambda s: int(s, 0),
                        default=DEFAULT_PID if not suppress else argparse.SUPPRESS,
                        help="USB PID（默认 0x%04X）" % DEFAULT_PID)
    parser.add_argument("--usb-interface", type=int,
                        default=DEFAULT_USB_INTERFACE if not suppress else argparse.SUPPRESS,
                        help="vendor interface 号（默认 2）")
    parser.add_argument("--ep-out", type=lambda s: int(s, 0),
                        default=DEFAULT_EP_OUT if not suppress else argparse.SUPPRESS)
    parser.add_argument("--ep-in", type=lambda s: int(s, 0),
                        default=DEFAULT_EP_IN if not suppress else argparse.SUPPRESS)
    parser.add_argument("--baud", type=int,
                        default=115200 if not suppress else argparse.SUPPRESS,
                        help="CDC 串口速率（默认 115200）")
    parser.add_argument("--timeout", type=float,
                        default=1.0 if not suppress else argparse.SUPPRESS,
                        help="单次请求超时秒数（默认 1.0）")
    parser.add_argument("--interface", default=default,
                        help="CAN 后端：slcan（CANable，默认）/pcan/socketcan/"
                             "gs_usb/kvaser/vector/…（python-can 的名字）")
    parser.add_argument("--channel", default=default,
                        help="CAN 通道：slcan=COMx / pcan=PCAN_USBBUS1 / "
                             "socketcan=can0；不给时按后端猜")
    parser.add_argument("--bitrate", type=int,
                        default=DEFAULT_CAN_BITRATE if not suppress else argparse.SUPPRESS,
                        help="仲裁域速率：Classic 下等于 config.can_baud（默认 1 Mbit/s）")
    parser.add_argument("--fd", action="store_true",
                        default=argparse.SUPPRESS if suppress else False,
                        help="CAN FD（config.can_baud > 1M）")
    parser.add_argument("--data-bitrate", type=int,
                        default=DEFAULT_CAN_DATA_BITRATE if not suppress else argparse.SUPPRESS,
                        help="FD 数据域速率，等于 config.can_baud（默认 5 Mbit/s）")
    parser.add_argument("--can-id", type=int,
                        default=DEFAULT_CAN_NODE_ID if not suppress else argparse.SUPPRESS,
                        help="设备节点 ID，等于 config.can_id（默认 1）")
    parser.add_argument("--master-id", type=lambda s: int(s, 0),
                        default=DEFAULT_CAN_MASTER_ID if not suppress else argparse.SUPPRESS,
                        help="本机主站 ID（默认 0xFE）")
    parser.add_argument("--tty-baudrate", type=int,
                        default=115200 if not suppress else argparse.SUPPRESS,
                        help="slcan 串口速率（默认 115200，适配器固件固定值）")
    parser.add_argument("--protocol", choices=("cyberbeast", "legacy", "canopen"),
                        default=argparse.SUPPRESS,
                        help="CAN 上运行的协议（默认 cyberbeast；legacy/canopen 只支持 "
                             "Classic，不能用 --fd/--port/--usb）")
    parser.add_argument("-v", "--verbose", action="count",
                        default=argparse.SUPPRESS if suppress else 0)


def build_parser():
    common = argparse.ArgumentParser(add_help=False)
    _add_connection_args(common, suppress=True)

    parser = argparse.ArgumentParser(
        prog="rmc",
        description="robot_mc endpoint 上位机（CAN 优先；兼容 mc_ep.py 的开发板 USB 入口）\n"
                    "不带子命令时进入交互 shell。",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog=__doc__,
        parents=[common])
    parser.add_argument("--version", action="version",
                        version="rmc %s (protocol %d)" % (__version__, PROTOCOL_VERSION))

    sub = parser.add_subparsers(dest="cmd")

    def add(name, help_text):
        return sub.add_parser(name, help=help_text, parents=[common])

    add("shell", "交互 shell（默认）")
    add("tree", "打印设备自带的参数树")

    p = add("dump", "读取所有可读参数")
    p.add_argument("--persist", action="store_true", help="只导出 persist 参数")
    p.add_argument("--json", default=None, help="另存为 JSON 文件")

    p = add("descriptor", "打印原始 JSON 描述符")
    p.add_argument("--raw", action="store_true", help="输出紧凑 JSON")

    p = add("scan", "只听 CAN 总线，列出节点与消息（不发帧）")
    p.add_argument("--seconds", type=float, default=2.0)

    p = add("probe", "链路诊断：监听总线并试读描述符")
    p.add_argument("--seconds", type=float, default=2.0)

    p = add("get", "读一个或多个参数")
    p.add_argument("names", nargs="+")

    p = add("set", "写一个参数（打印读回的实际值）")
    p.add_argument("name")
    p.add_argument("value")
    p.add_argument("--no-verify", action="store_true",
                   help="只发写请求，不读回（CAN ACK 无状态，不推荐）")

    p = add("call", "执行一个 action.* 端点")
    p.add_argument("names", nargs="+")
    p.add_argument("--read", action="store_true",
                   help="用“读”请求触发（ODrive/JointSDK 的做法；固件两种都接受）")

    p = add("monitor", "周期读取若干参数")
    p.add_argument("names", nargs="+")
    p.add_argument("--rate", type=float, default=10.0, help="刷新率 Hz（默认 10）")
    p.add_argument("--count", type=int, default=None, help="采多少行后退出（默认一直跑）")

    p = add("backup", "把 persist 参数导出为 JSON")
    p.add_argument("file")

    p = add("restore", "把 JSON 里的 persist 参数写回设备（默认 dry-run）")
    p.add_argument("file")
    p.add_argument("--yes", action="store_true", help="真的写入（默认只显示 diff）")
    p.add_argument("--save", action="store_true", help="写完后调用 action.save")

    def add_reset_args(p, defaults, allow_defaults=False):
        p.add_argument("--yes", action="store_true", help="确认执行（不可逆）")
        if allow_defaults:
            p.add_argument("--defaults", action="store_true",
                           help="只写默认值（action.reset_config），不擦配置页")
        p.add_argument("--bootloader", dest="bootloader", action="store_true",
                       help="App 连不上 / 已在 bootloader：直接通过 OpenBootloader "
                            "擦两页配置（只支持擦除）")
        p.add_argument("--no-enter", dest="bootloader", action="store_true",
                       help="--bootloader 的别名：设备已在 bootloader，不连 App")
        p.add_argument("--wait", type=float, default=None,
                       help="等待秒数。App 路径：等设备重启（默认 3）；"
                            "bootloader 路径：等 SYNC 握手（默认进过 App 时不等，"
                            "否则 %d）" % int(ota.RECOVERY_WAIT))
        p.add_argument("--go-addr", type=lambda s: int(s, 0), default=ota.APP_BASE,
                       help="bootloader 擦完跳转地址（默认 0x%08X；"
                            "0 = 停在 bootloader）" % ota.APP_BASE)
        p.add_argument("--erase-timeout", type=float, default=120.0,
                       help="bootloader 擦除的 ACK 超时秒数（默认 120）")
        p.add_argument("--no-verify", action="store_true",
                       help="不等待重启/不自动重连核对；bootloader 路径同时跳过整页回读")
        p.add_argument("--no-check", action="store_true",
                       help="擦完不重新连 App 核对出厂默认值")
        p.set_defaults(reset_defaults=defaults)

    add_reset_args(add("factory-reset",
                       "恢复出厂并重启：默认删除配置区（action.erase_config）"),
                   False, allow_defaults=True)
    add_reset_args(add("erase-config", "删除配置区（action.erase_config）并重启"), False)
    add_reset_args(add("reset-config", "写出厂默认值（action.reset_config）并重启"), True)

    p = add("motion", "走 CSP/CSV（CYBERBEAST / LEGACY / CANopen 都支持；会动电机）")
    p.add_argument("mode", choices=("csp", "csv", "torque", "current"),
                   help="csp = 位置，csv = 速度，torque/current = 转矩/电流")
    p.add_argument("--position", type=float, default=None,
                   help="目标位置（输出轴转；省略 = 保持当前位置，仅 csp）")
    p.add_argument("--velocity", type=float, default=0.0,
                   help="目标速度（输出轴 RPM；csv）或 CSP 的速度限幅")
    p.add_argument("--torque", type=float, default=0.0,
                   help="目标转矩（输出轴 N·m；torque）")
    p.add_argument("--current", type=float, default=None,
                   help="电流限幅（电机端 A；默认读 config.i_max）")
    p.add_argument("--duration", type=float, default=3.0, help="运动时长秒（默认 3）")
    p.add_argument("--rate", type=float, default=50.0, help="命令频率 Hz（默认 50）")
    p.add_argument("--enable", action="store_true",
                   help="真的使能电机（不加只打印计划/只读检查）")
    p.add_argument("--csv", default=None, help="把采样写成 CSV 文件")

    def add_liveplotter(name, help_text):
        p = sub.add_parser(name, parents=[common], help=help_text)
        p.add_argument("names", nargs="+")
        p.add_argument("--rate", type=float, default=20.0)
        p.add_argument("--window", type=float, default=10.0, help="显示窗口秒数")
        p.add_argument("--duration", type=float, default=None, help="运行多少秒后退出")
        return p

    add_liveplotter("liveplotter", "实时曲线（需要 matplotlib）")
    add_liveplotter("plot", argparse.SUPPRESS).set_defaults(cmd="liveplotter")

    p = add("bench", "单关节实时台架：CSP/MIT 帧 + 伺服环 + 时延统计（会动电机）")
    p.add_argument("--enable", action="store_true",
                   help="真的使能电机并运动（不加只做只读检查）")
    p.add_argument("--profile", choices=("hold", "sine", "step"), default="hold")
    p.add_argument("--amplitude", type=float, default=0.1,
                   help="正弦/阶跃幅值 rad（默认 0.1）")
    p.add_argument("--period", type=float, default=2.0, help="正弦/阶跃周期 s")
    p.add_argument("--duration", type=float, default=5.0, help="运动时长 s")
    p.add_argument("--rate", type=float, default=100.0, help="伺服环频率 Hz")
    p.add_argument("--mode", choices=("csp", "mit"), default="csp",
                   help="控制帧（默认 CSP：纯位置语义）")
    p.add_argument("--kp", type=float, default=20.0, help="MIT 模式的位置增益")
    p.add_argument("--kd", type=float, default=1.0, help="MIT 模式的速度增益")
    p.add_argument("--input-mode", type=int, default=None,
                   help="顺手写 config.input_mode（5=梯形规划，10=S 曲线）")
    p.add_argument("--can-timeout", type=int, default=None,
                   help="顺手写 config.can_timeout（毫秒；建议 300~500）")
    p.add_argument("--save", action="store_true", help="配置写完后 action.save")

    def add_upgrade_args(p):
        p.add_argument("--addr", type=lambda s: int(s, 0), default=None,
                       help=".bin 的加载地址（默认 0x%08X）。.hex 自带段地址，"
                            "一般不要传（传了会把文件压平成从该地址开始的连续镜像）"
                            % ota.APP_BASE)
        p.add_argument("--erase", choices=("auto", "pages", "none"), default="auto",
                       help="auto = 只擦镜像覆盖的页（默认，推荐）；"
                            "pages = 用 --pages 指定；none = 不擦")
        p.add_argument("--pages", default="",
                       help="--erase pages 时的页号，例如 4,5（只允许 App 区页）")
        p.add_argument("--chunk-size", type=int, default=256,
                       help="写入块大小 1..256（默认 256）")
        p.add_argument("--no-verify", action="store_true",
                       help="跳过回读校验（不推荐）")
        p.add_argument("--go-addr", type=lambda s: int(s, 0), default=ota.APP_BASE,
                       help="升级后跳转地址（默认 0x%08X；0 = 不跳转）"
                            % ota.APP_BASE)
        p.add_argument("--erase-timeout", type=float, default=120.0,
                       help="擦除的 ACK 超时秒数（默认 120）")
        p.add_argument("--no-check", action="store_true",
                       help="跳转后不重新连 App 核对版本/配置")

    p = add("flash", "CAN OTA 升级固件（进 OpenBootloader → 擦除 → 写入 → 校验 → 跳回 App）")
    p.add_argument("firmware", help=".bin（配 --addr）或 .hex 固件文件")
    add_upgrade_args(p)
    p.add_argument("--no-enter", action="store_true",
                   help="设备已在 bootloader 里：不连 App、不发 enter_bootloader_mode")
    p.add_argument("--wait", type=float, default=None,
                   help="等 bootloader 握手的秒数。默认：进过 App 时不等；"
                        "连不上 App / --no-enter 时自动等 %d s（0 = 不等）"
                        % int(ota.RECOVERY_WAIT))

    p = add("recover", "变砖恢复：持续发 SYNC 抓 bootloader 握手窗口，然后（可选）刷机")
    p.add_argument("firmware", nargs="?", default=None,
                   help="固件文件；不给就只把设备停在 bootloader 里")
    add_upgrade_args(p)
    p.add_argument("--wait", type=float, default=60.0,
                   help="持续重试 SYNC 的秒数（默认 60；期间给板子上电/复位）")

    add("version", "打印版本")
    return parser


def _get(args, name, default):
    value = getattr(args, name, None)
    return default if value is None else value


def connection_kwargs(args):
    """CLI 选项 -> rmc.connect() 的关键字参数。"""
    port = _get(args, "port", None)
    use_usb = bool(_get(args, "usb", False))
    timeout = _get(args, "timeout", 1.0)
    protocol = _get(args, "protocol", "cyberbeast")
    if port and use_usb:
        raise EpError("--port 和 --usb 只能选一个")
    if bool(_get(args, "can", False)) and (port or use_usb):
        raise EpError("--can 与 --port/--usb 互斥")
    if protocol != "cyberbeast":
        if port or use_usb:
            raise EpError("--protocol %s 只走 CAN：去掉 --port/--usb" % protocol)
        if bool(_get(args, "fd", False)):
            raise EpError("--protocol %s 只支持 Classic（去掉 --fd）" % protocol)
    if port:
        return {"port": port, "timeout": timeout, "baud": _get(args, "baud", 115200)}
    if use_usb:
        return {
            "usb": True,
            "timeout": timeout,
            "vid": _get(args, "vid", DEFAULT_VID),
            "pid": _get(args, "pid", DEFAULT_PID),
            "usb_interface": _get(args, "usb_interface", DEFAULT_USB_INTERFACE),
            "ep_out": _get(args, "ep_out", DEFAULT_EP_OUT),
            "ep_in": _get(args, "ep_in", DEFAULT_EP_IN),
        }
    return {
        "interface": _get(args, "interface", DEFAULT_CAN_INTERFACE),
        "channel": _get(args, "channel", None),
        "bitrate": _get(args, "bitrate", DEFAULT_CAN_BITRATE),
        "fd": bool(_get(args, "fd", False)),
        "data_bitrate": _get(args, "data_bitrate", DEFAULT_CAN_DATA_BITRATE),
        "node_id": _get(args, "can_id", DEFAULT_CAN_NODE_ID),
        "master_id": _get(args, "master_id", DEFAULT_CAN_MASTER_ID),
        "timeout": timeout,
        "tty_baudrate": _get(args, "tty_baudrate", 115200),
        "protocol": protocol,
    }


def _open_device(args, fetch=True):
    return connect(fetch=fetch, **connection_kwargs(args))


# --------------------------------------------------------------------------
# 子命令
# --------------------------------------------------------------------------


def cmd_tree(dev, args):
    print_tree(dev)
    return 0


def cmd_dump(dev, args):
    rows = {}
    for ep in dev.endpoints:
        if ep["type"] in ("void", "function") or ep["access"] not in ("r", "rw"):
            continue
        if getattr(args, "persist", False) and not ep.get("persist"):
            continue
        try:
            value = dev.read(ep["name"])
            rows[ep["name"]] = value
            print("%-36s %s" % (ep["name"], format_value(value)))
        except EpError as e:
            print("%-36s <错误: %s>" % (ep["name"], e))
    if getattr(args, "json", None):
        with open(args.json, "w", encoding="utf-8") as handle:
            json.dump(rows, handle, indent=2, ensure_ascii=False)
        print("已写入 %s（%d 项）" % (args.json, len(rows)), file=sys.stderr)
    return 0


def cmd_get(dev, args):
    values = []
    for name in args.names:
        value = dev.read(name)
        values.append((name, value))
    if len(values) == 1:
        print(format_value(values[0][1]))
    else:
        for name, value in values:
            print("%-36s %s" % (name, format_value(value)))
    return 0


def cmd_set(dev, args):
    ep = dev._entry(args.name)
    from .protocol import parse_value
    try:
        requested = parse_value(args.value, ep["type"])
    except (TypeError, ValueError) as e:
        raise EpError(str(e))
    actual = dev.write(args.name, requested, verify=not args.no_verify)
    print(format_value(actual) if actual is not None else "OK")
    if actual is not None and actual != requested:
        print("注意: 请求 %s，设备读回 %s（被限幅或被拒绝）"
              % (format_value(requested), format_value(actual)), file=sys.stderr)
    return 0


def cmd_call(dev, args):
    for name in args.names:
        dev.call(name, via_read=args.read)
    print("OK")
    return 0


def cmd_monitor(dev, args):
    ops.monitor(dev, args.names, rate=args.rate, count=args.count)
    return 0


def cmd_descriptor(dev, args):
    if args.raw:
        print(json.dumps(dev.endpoints, separators=(",", ":")))
    else:
        print(json.dumps(dev.endpoints, indent=2, ensure_ascii=False))
    print("// %d endpoints, CRC16=0x%04X" % (len(dev.endpoints), dev.json_crc),
          file=sys.stderr)
    return 0


def cmd_scan(args):
    kwargs = connection_kwargs(args)
    if kwargs.get("port") or kwargs.get("usb"):
        raise EpError("scan 只在 --can 下可用")
    protocol = kwargs.get("protocol", "cyberbeast")
    kwargs.pop("timeout", None)
    kwargs.pop("protocol", None)
    by_source = ops.scan(args.seconds, protocol=protocol, **kwargs)
    ops.print_scan(by_source, kwargs.get("node_id"), protocol=protocol)
    return 0


def cmd_probe(dev, args):
    return 0 if ops.probe(dev, seconds=args.seconds) else 3


def cmd_backup(dev, args):
    data = dev.backup()
    with open(args.file, "w", encoding="utf-8") as handle:
        json.dump(data, handle, indent=2, ensure_ascii=False)
    print("已写入 %s（%d 项，描述符 CRC %s）"
          % (args.file, len(data["values"]), data["descriptor_crc"]))
    if data.get("errors"):
        print("有 %d 项读取失败（已记录在 errors 里）" % len(data["errors"]),
              file=sys.stderr)
    return 0


def cmd_restore(dev, args):
    with open(args.file, "r", encoding="utf-8") as handle:
        data = json.load(handle)
    results = dev.restore(data, dry_run=not args.yes)
    changed = print_restore(results)
    if not args.yes:
        print("dry-run：加 --yes 才会写入；再加 --save 写 flash。")
        return 0
    if args.save and changed:
        if dev.save():
            print("已调用 action.save。")
        else:
            print("固件没有 action.save。", file=sys.stderr)
    return 0


def cmd_factory_reset(dev, args):
    from .reset import factory_reset, raw_factory_reset, verify_defaults

    mode = "defaults" if (getattr(args, "defaults", False)
                          or getattr(args, "reset_defaults", False)) else "erase"
    if not args.yes:
        if mode == "erase":
            print("这是不可逆操作：擦除两页配置（0x0807C000/0x0807E000），"
                  "重启后参数/零点/标定全部回到默认值。", file=sys.stderr)
        else:
            print("这是不可逆操作：把出厂默认值写进 flash，重启后参数/零点/标定"
                  "全部回到默认值。", file=sys.stderr)
        print("确认后加 --yes 再执行。", file=sys.stderr)
        return 2
    if getattr(args, "bootloader", False):
        if mode != "erase":
            print("错误: --defaults 不能和 --bootloader 一起用"
                  "（bootloader 只能整页擦除配置区）。", file=sys.stderr)
            return 2
        return _erase_config_via_bootloader(args)
    protocol = _get(args, "protocol", "cyberbeast")
    if protocol != "cyberbeast":
        raw_factory_reset(protocol, connection_kwargs(args), mode=mode,
                          wait=_reboot_wait(args), verify=not args.no_verify,
                          log=print)
        return 0
    if dev is None:
        # main 连不上 App 时把 dev 传成 None：按"设备停在 bootloader"继续。
        if mode != "erase":
            raise EpError("连不上 App，无法写默认值；"
                          "可改用 --bootloader 擦两页配置（等价恢复出厂）")
        return _erase_config_via_bootloader(args)
    factory_reset(dev, mode=mode, wait=_reboot_wait(args),
                  verify=not args.no_verify, log=print)
    return 0


def _reboot_wait(args):
    """App 路径的等待秒数（默认 3 s，保持旧行为）。"""
    wait = getattr(args, "wait", None)
    return 3.0 if wait is None else wait


def _factory_default_kwargs(kwargs):
    """恢复出厂后应该用的连接参数（CYBERBEAST / Classic 1 Mbit/s / node 1）。"""
    return {
        "interface": kwargs["interface"],
        "channel": kwargs["channel"],
        "bitrate": DEFAULT_CAN_BITRATE,
        "fd": False,
        "data_bitrate": kwargs.get("data_bitrate", DEFAULT_CAN_DATA_BITRATE),
        "node_id": DEFAULT_CAN_NODE_ID,
        "master_id": kwargs.get("master_id", DEFAULT_CAN_MASTER_ID),
        "timeout": float(kwargs.get("timeout", 1.0)),
        "tty_baudrate": kwargs.get("tty_baudrate", 115200),
    }


def _erase_config_via_bootloader(args):
    """恢复出厂（bootloader 路径）：只擦两页配置，App 连不上也能用。"""
    from .reset import verify_defaults

    if _get(args, "port", None) or _get(args, "usb", False):
        raise EpError("erase-config --bootloader 只走 CAN/OpenBootloader 协议："
                      "--port/--usb 不能用。USB-CDC 升级请用 --interface slcan "
                      "--channel COMx，或外部 CANable/PCAN")
    log = _flash_log
    kwargs = _flash_kwargs(args)
    _socketcan_guard(args, kwargs, subcommand="erase-config")
    go_addr = None if args.go_addr == 0 else args.go_addr

    entered = False
    if not getattr(args, "bootloader", False):
        device = None
        try:
            device = connect(fetch=True, **kwargs)
        except EpError as error:
            # App 连不上也能恢复出厂：按"设备停在 bootloader"继续。
            print("连不上 App（%s）——按“设备停在 bootloader”继续"
                  % str(error).splitlines()[0], flush=True)
        if device is not None:
            try:
                info = device.info()
                print("设备   : %s  serial=%s  can_id=%s"
                      % (device.describe(), info.get("serial_number"),
                         info.get("can_id")))
                print("当前   : prefs_loaded=%s  prefs_sequence=%s"
                      % (info.get("prefs_loaded"), info.get("prefs_sequence")))
                ota.enter_bootloader(device, log=log)
                entered = True
            finally:
                # 同 rmc flash：先关掉 App 速率的总线，再等它停到 bootloader。
                device.close()
            time.sleep(ota.RESET_SETTLE)

    wait = args.wait
    if wait is None:
        wait = 0.0 if entered else ota.RECOVERY_WAIT
        if not entered:
            print("若设备是从坏镜像启动的，请现在给板子上电/复位（最多等 %.0f s）"
                  % wait, flush=True)

    if entered and kwargs["interface"] == "slcan":
        # App→bootloader 复位后 USB-CDC 的 COM 口会短暂消失，重新枚举后
        # 才回来（同一 VID/PID/序列号 => 同一 COM 口号）。不要只开一次：
        # 等它回来并直接做 SYNC 探测，避免把旧的 App 句柄交给 upgrade()。
        seconds = args.wait if args.wait is not None else 5.0
        try:
            bus, used_channel = ota.open_bootloader_bus_wait(
                kwargs["interface"], kwargs["channel"], kwargs["tty_baudrate"],
                seconds, timeout=kwargs["timeout"], log=log)
        except EpError as error:
            print("错误: %s" % error, file=sys.stderr)
            _recovery_hint(kwargs, None)
            return 2
        kwargs["channel"] = used_channel
        wait = 0.0      # open_bootloader_bus_wait() 已经完成 SYNC
    else:
        bus = ota.open_bootloader_bus(kwargs["interface"], kwargs["channel"],
                                      kwargs["tty_baudrate"], log=log)
    try:
        try:
            if wait > 0:
                _wait_for_bootloader(bus, wait, log)
            result = ota.erase_config_pages(
                bus, timeout=kwargs["timeout"],
                erase_timeout=args.erase_timeout,
                verify=not args.no_verify, go_addr=go_addr, log=log)
        except EpError as error:
            print("错误: %s" % error, file=sys.stderr)
            _recovery_hint(kwargs, None)
            return 2
    finally:
        bus.close()

    print("已擦除配置页 %s（回读校验 %s）"
          % (result["pages"], "通过" if result["verified"] else "跳过"))
    if result["go_addr"] is None:
        print("未跳转（--go-addr 0）：设备停在 bootloader，断电重启即回到 App。")
        return 0
    if args.no_check or args.no_verify:
        return 0
    if kwargs["interface"] == "socketcan":
        # socketcan 的速率归内核管：擦完 App 回到 1 Mbit/s，工具没法替用户改接口。
        print("提示: socketcan 的速率由内核设置，无法自动切回出厂默认 1 Mbit/s，"
              "跳过自动核对。\n"
              "  手动核对：\n"
              "    sudo ip link set %s down && sudo ip link set %s up type can bitrate 1000000\n"
              "    rmc --interface socketcan --channel %s get system.prefs_loaded   # false"
              % (kwargs["channel"], kwargs["channel"], kwargs["channel"]))
        return 0
    try:
        verify_defaults(_factory_default_kwargs(kwargs), "erase", wait=3.0,
                        log=print)
    except EpError as error:
        print("⚠ 配置已擦除，但核对失败：%s" % error)
        print("  App 可能起不来（用 `rmc recover <固件> --wait 60` 重刷）。")
        return 1
    print("恢复出厂完成。标定已清空：`rmc call action.calibrate`，"
          "完成后 `rmc call action.save`。")
    return 0


def cmd_motion(dev, args):
    from . import motion

    return motion.run(
        dev, args.mode,
        position=args.position, velocity=args.velocity,
        torque=args.torque, current=args.current,
        duration=args.duration, rate=args.rate,
        enable=args.enable, csv_path=args.csv, log=print)


def cmd_liveplotter(dev, args):
    from . import liveplot
    liveplot.run(dev, args.names, rate=args.rate, window=args.window,
                 duration=args.duration)
    return 0


def cmd_shell(args):
    from .shell import ShellSession, launch_shell

    kwargs = connection_kwargs(args)
    can_manager = CanBusManager()
    explicit_port = bool(_get(args, "port", None))
    explicit_usb = bool(_get(args, "usb", False))
    explicit_can = bool(_get(args, "channel", None) or _get(args, "interface", None)) \
        and not (explicit_port or explicit_usb)
    include_usb = not explicit_can
    devices, errors = discover_devices(
        kwargs, include_can=not (explicit_port or explicit_usb),
        include_usb=include_usb, port=_get(args, "port", None),
        cdc=not explicit_usb, vendor=not explicit_port,
        seconds=1.0, can_manager=can_manager)
    session = ShellSession(connect_kwargs=kwargs, can_manager=can_manager)
    session.discovery_errors = errors
    session.discovery_options = {
        "include_can": not (explicit_port or explicit_usb),
        "include_usb": include_usb,
        "cdc": not explicit_usb,
        "vendor": not explicit_port,
    }
    session.verbose = bool(_get(args, "verbose", 0))
    session.explicit_port = explicit_port
    session.explicit_usb = explicit_usb
    for device in devices:
        session.register(device)
    launch_shell(session)
    return 0


def cmd_version():
    print("rmc %s (protocol %d)" % (__version__, PROTOCOL_VERSION))
    return 0


# --------------------------------------------------------------------------
# bench：单关节实时台架
# --------------------------------------------------------------------------


def _bench_ranges(dev):
    """把设备里的 config.* 变成 MIT 帧量程与伺服环参数。"""
    from .realtime import CB_MIT_POS_MAX, MitRanges

    def read(name, default=0.0):
        try:
            return float(dev.read(name))
        except (EpError, KeyError, TypeError, ValueError):
            return default

    p_max = read("config.p_max")
    v_max = read("config.v_max", 65.0)
    kp_max = read("config.kp_max", 500.0)
    kd_max = read("config.kd_max", 5.0)
    i_max = read("config.i_max", 12.0)
    gr = read("config.gr", 1.0) or 1.0
    kt = read("config.kt", 1.0) or 1.0
    tau_max = read("config.mit_tau_max") or (i_max * kt * gr)
    return {
        "ranges": MitRanges(pos_max=p_max if p_max > 0 else CB_MIT_POS_MAX,
                            vel_max=v_max, kp_max=kp_max, kd_max=kd_max,
                            tau_max=tau_max, cur_max=i_max * gr),
        "i_max": i_max,
        "gr": gr,
        "p_max": p_max,
        "v_max": v_max,
    }


def _bench_wait_mode(dev, want, timeout=2.0):
    import time
    end = time.time() + timeout
    while time.time() < end:
        try:
            if int(dev.read("telemetry.mode")) == want:
                return True
        except EpError:
            pass
        time.sleep(0.05)
    return False


def cmd_bench(args):
    if _get(args, "protocol", "cyberbeast") != "cyberbeast":
        raise EpError("bench 只支持 CYBERBEAST；用 motion 走 LEGACY/CANopen")
    """一条总线 + 一个读线程：SDO 走 CanLink，控制帧走实时层。"""
    import math
    import time

    from .device import Device
    from .realtime import CyberBeastMaster, ServoLoop, open_bus
    from .transport.can import CanLink

    if _get(args, "port", None) or _get(args, "usb", False):
        raise EpError("bench 只走 CAN；--port/--usb 是 CDC/vendor 的旧入口（scan 同规则）")
    if not (0.0 < args.rate <= 500.0):
        raise EpError("--rate 必须在 (0, 500] Hz 之间")

    interface = _get(args, "interface", DEFAULT_CAN_INTERFACE)
    channel = _get(args, "channel", None)
    if not channel:
        from .transport.can import guess_can_channel
        channel = guess_can_channel(interface)
    bitrate = _get(args, "bitrate", DEFAULT_CAN_BITRATE)
    fd = bool(_get(args, "fd", False))
    data_bitrate = _get(args, "data_bitrate", DEFAULT_CAN_DATA_BITRATE)
    node = _get(args, "can_id", DEFAULT_CAN_NODE_ID)
    master_id = _get(args, "master_id", DEFAULT_CAN_MASTER_ID)

    bus = master = dev = None
    loop = None
    enabled = False
    try:
        bus = open_bus(interface, channel, bitrate, fd, data_bitrate,
                       _get(args, "tty_baudrate", 115200))
        master = CyberBeastMaster(bus, master_id=master_id).start()
        link = CanLink(interface=interface, channel=channel, bitrate=bitrate,
                       fd=fd, data_bitrate=data_bitrate, node_id=node,
                       master_id=master_id,
                       timeout=float(_get(args, "timeout", 1.0)),
                       bus=master.bus_view)
        dev = Device(link=link)

        dev.fetch_descriptor()
        dev.read_serial_number()
        info = dev.info()
        lim = _bench_ranges(dev)
        master.set_ranges(lim["ranges"])
        master.gear_ratio = lim["gr"]        # 心跳里的电机端 turns → 输出轴 rad
        print("设备   : %s  node=%d  串口=%s" % (
            dev.describe(), node, dev.serial_number_hex or "?"))
        fw = "%s.%s.%s" % (info.get("fw_version_major", "?"),
                           info.get("fw_version_minor", "?"),
                           info.get("fw_version_revision", "?"))
        print("固件   : %s" % fw)
        print("协议   : %s" % ("CYBERBEAST",))
        print("量程   : %s" % (lim["ranges"],))
        print("限位   : p_max=%g rad  v_max=%g rad/s  i_max=%g A  GR=%g"
              % (lim["p_max"], lim["v_max"], lim["i_max"], lim["gr"]))
        print("当前   : mode=%s  pos=%.4f rad" % (
            dev.read("telemetry.mode"), dev.read("telemetry.position")))

        wrote = False
        if args.input_mode is not None:
            print("写 config.input_mode = %d" % args.input_mode)
            dev.write("config.input_mode", args.input_mode, verify=True)
            wrote = True
        if args.can_timeout is not None:
            print("写 config.can_timeout = %d ms" % args.can_timeout)
            dev.write("config.can_timeout", args.can_timeout, verify=True)
            wrote = True
        if args.save:
            if not wrote:
                print("提示：没有改任何参数，--save 仍会把当前配置写一遍")
            dev.call("action.save")
            status = None
            if "system.save_status" in dev.by_name:
                status = int(dev.read("system.save_status"))
            print("action.save 已发送（save_status=%s；1 = 成功，0 = 被拒绝/进行中）"
                  % ("?" if status is None else status))

        if not args.enable:
            print("只读检查完成（未加 --enable，不动电机）")
            return 0

        # ---- 使能序列：清故障 → 进 MOTOR → 等 FSM 状态 ----
        dev.call("action.clear_fault")
        if not _bench_wait_mode(dev, 0, 2.0):
            raise EpError("清故障后没有回到 MENU_MODE（当前 %s），"
                          "先 `rmc get telemetry.fault` 看故障位"
                          % dev.read("telemetry.mode"))
        dev.call("action.motor_mode")
        if not _bench_wait_mode(dev, 2, 2.0):
            raise EpError("没能进入 MOTOR_MODE：常见原因是未标定"
                          "（PRE_CALIBRATED=0）或仍有锁存故障")
        print("已进入 MOTOR_MODE")
        enabled = True

        start_pos = float(dev.read("telemetry.position"))
        loop = ServoLoop(
            master, {"joint": node}, rate=args.rate, mode=args.mode,
            gear_ratio=lim["gr"], i_max=lim["i_max"],
            ranges=lim["ranges"], vel_limit=lim["v_max"], fd=fd)
        loop.seed("joint", start_pos)
        loop.set_gains(kp=args.kp, kd=args.kd)
        loop.set_target("joint", start_pos)
        loop.start()

        t0 = time.time()
        err_sum = 0.0
        err_n = 0
        print("运行 %s：幅值 %.3f rad，周期 %.1f s，%.0f s（Ctrl+C 停）"
              % (args.profile, args.amplitude, args.period, args.duration))
        try:
            while time.time() - t0 < args.duration:
                # 反馈看门狗：固件不回帧时继续盲发没有意义，而且"看起来在跑"
                age = master.state_age(node)
                if age is None or age > 0.5:
                    raise EpError("反馈中断（%.1f s 没收到控制帧反馈），已停止下发"
                                  % (age if age is not None else -1))
                state = master.state(node) or {}
                if state.get("err", 0) != 0:
                    raise EpError("驱动器报错 %s，已停止下发"
                                  % state.get("err_name"))
                t = time.time() - t0
                if args.profile == "sine":
                    tgt = start_pos + args.amplitude * math.sin(
                        2 * math.pi * t / max(args.period, 1e-3))
                elif args.profile == "step":
                    phase = (t % args.period) / max(args.period, 1e-3)
                    tgt = start_pos + (args.amplitude if phase < 0.5
                                       else -args.amplitude)
                else:
                    tgt = start_pos
                loop.set_target("joint", tgt)
                if "pos" in state:
                    err_sum += abs(state["pos"] - tgt)
                    err_n += 1
                time.sleep(0.02)
        except KeyboardInterrupt:
            print("中断")
        finally:
            loop.stop()
        stats = loop.stats()
        state = master.state(node) or {}
        print("伺服   : 发出 %d 帧，实测 %.1f Hz，最大间隔 %.1f ms，迟到 %d，异常 %d"
              % (stats["sent"], stats["rate_hz"], stats["max_gap_ms"],
                 stats["late"], stats["errors"]))
        if stats["last_error"]:
            print("       最后异常: %s" % stats["last_error"])
        print("总线   : 收到 %d 帧 / 丢弃 %d / 心跳 %d"
              % (master.frames_rx, master.frames_dropped, master.heartbeats))
        print("反馈   : mode=%s err=%s pos=%.4f rad vel=%.3f rad/s 温度 %.0f/%.0f °C"
              % (state.get("mode_name", "?"), state.get("err_name", "?"),
                 state.get("pos", float("nan")), state.get("vel", float("nan")),
                 state.get("mot_temp", float("nan")),
                 state.get("mos_temp", float("nan"))))
        if err_n:
            print("跟踪   : 平均 |目标-实际| = %.4f rad（%d 次采样）"
                  % (err_sum / err_n, err_n))
        return 0
    finally:
        # 无论怎么退出：停环 → 尽力回 MENU → 验证 → 关总线。任何一步失败都只
        # 打印，不能让后面的清理被跳过。
        if loop is not None:
            try:
                loop.stop()
            except Exception:
                pass
        if dev is not None and enabled:
            try:
                dev.call("action.idle_mode")
                if not _bench_wait_mode(dev, 0, 1.5):
                    print("警告: 已发 action.idle_mode，但未确认回到 MENU_MODE"
                          "（当前 %s）" % dev.read("telemetry.mode"),
                          file=sys.stderr)
                else:
                    print("已回 MENU_MODE（门极关闭）")
            except Exception as exc:
                print("警告: 退出时关闭门极失败：%s" % exc, file=sys.stderr)
        if master is not None:
            try:
                master.stop()
            except Exception:
                pass
        if bus is not None:
            try:
                bus.close()
            except Exception:
                pass


# --------------------------------------------------------------------------
# flash：CAN OTA（OpenBootloader）
# --------------------------------------------------------------------------


def _flash_log(message):
    print(message, flush=True)


def _flash_connection_kwargs(args):
    """App 侧的连接参数（进入 bootloader 前要按 App 的速率/协议连一次）。"""
    return {
        "interface": _get(args, "interface", DEFAULT_CAN_INTERFACE),
        "channel": _get(args, "channel", None),
        "bitrate": _get(args, "bitrate", DEFAULT_CAN_BITRATE),
        "fd": bool(_get(args, "fd", False)),
        "data_bitrate": _get(args, "data_bitrate", DEFAULT_CAN_DATA_BITRATE),
        "node_id": _get(args, "can_id", DEFAULT_CAN_NODE_ID),
        "master_id": _get(args, "master_id", DEFAULT_CAN_MASTER_ID),
        "timeout": float(_get(args, "timeout", 1.0)),
        "tty_baudrate": _get(args, "tty_baudrate", 115200),
    }


def _firmware_text(info):
    parts = [info.get("fw_version_" + key) for key in ("major", "minor", "revision")]
    if any(part is None for part in parts):
        return "unknown"
    return ".".join(str(int(part)) for part in parts)


def _post_flash_check(kwargs, before):
    """跳转后重新连 App：顺带做描述符 CRC 自检，并核对配置有没有被擦掉。"""
    deadline = time.time() + 6.0
    device = None
    last_error = None
    while time.time() < deadline:
        try:
            device = connect(**kwargs)
            break
        except Exception as error:      # App 可能还在启动/bootloader 200 ms 窗口
            last_error = error
            time.sleep(0.3)
    if device is None:
        print("⚠ 写入完成，但 %.0f s 内没连上 App：%s" % (6.0, last_error))
        print("  核对 --bitrate/--fd 是否等于设备的 config.can_baud；"
              "设备仍在 bootloader 里，可加 --no-enter 重刷。")
        return False
    try:
        info = device.info()
        print("新固件 : %s  prefs_loaded=%s  prefs_sequence=%s  描述符 CRC 0x%04X"
              % (_firmware_text(info), info.get("prefs_loaded"),
                 info.get("prefs_sequence"), device.json_crc))
        ok = True
        if info.get("prefs_loaded") is False:
            print("⚠ prefs_loaded = false：配置块没读出来（参数是默认值）。"
                  "查擦除范围，或从 backup 恢复后重新标定。")
            ok = False
        old_sequence = before.get("prefs_sequence")
        new_sequence = info.get("prefs_sequence")
        if old_sequence is not None and new_sequence is not None \
                and old_sequence != new_sequence:
            print("提示: prefs_sequence %s → %s"
                  "（描述符增删参数时首启会重写一次配置块，属正常）"
                  % (old_sequence, new_sequence))
        if before.get("fw") and before["fw"] == tuple(
                info.get("fw_version_" + key) for key in ("major", "minor", "revision")):
            print("提示: 版本号与升级前相同——确认刷的镜像就是预期的版本。")
        return ok
    finally:
        device.close()


def _upgrade_options(args):
    """flash / recover 共用的 OTA 参数校验。"""
    if not 1 <= args.chunk_size <= 256:
        raise EpError("--chunk-size 必须是 1..256")
    erase = args.erase
    pages = ota.parse_page_list(args.pages) if erase == "pages" else None
    if erase == "pages" and not pages:
        raise EpError("--erase pages 需要 --pages 4,5,...")
    go_addr = None if args.go_addr == 0 else args.go_addr
    return erase, pages, go_addr


def _flash_kwargs(args):
    kwargs = _flash_connection_kwargs(args)
    if not kwargs["channel"]:
        from .transport.can import guess_can_channel
        kwargs["channel"] = guess_can_channel(kwargs["interface"])
    return kwargs


def _socketcan_guard(args, kwargs, subcommand="flash", firmware=None):
    """socketcan 的速率归内核管（python-can 不会改），bootloader 固定 500 kbit/s。
    App 与 bootloader 速率不同时没法在同一条命令里切换，只能分两步。"""
    if kwargs["interface"] != "socketcan" \
            or getattr(args, "no_enter", False) \
            or getattr(args, "bootloader", False) \
            or kwargs["bitrate"] == ota.BOOTLOADER_BITRATE:
        return
    channel = kwargs["channel"]
    if subcommand == "flash":
        tail = "flash %s --no-enter" % firmware
    else:
        tail = "erase-config --yes --no-enter"
    raise EpError(
        "socketcan 的速率只能由内核设置，而 bootloader 固定 500 kbit/s。\n"
        "App 与 bootloader 速率不同，没法在同一条命令里切换，请分两步：\n"
        "  1) rmc --interface socketcan --channel %s call action.enter_bootloader_mode\n"
        "  2) sudo ip link set %s down && "
        "sudo ip link set %s up type can bitrate 500000\n"
        "  3) rmc --interface socketcan --channel %s %s"
        % (channel, channel, channel, channel, tail))


def _recovery_hint(kwargs, firmware):
    channel = (" --channel %s" % kwargs["channel"]) if kwargs.get("channel") else ""
    print("\n恢复提示（不需要 J-Link）：", file=sys.stderr)
    print("  rmc --interface %s%s recover %s --wait 60"
          % (kwargs["interface"], channel, firmware or "<固件>"), file=sys.stderr)
    print("  运行后按提示给板子上电/复位；bootloader 每次复位只有 200 ms 的握手窗口。",
          file=sys.stderr)


def _wait_for_bootloader(bus, seconds, log):
    if not ota.wait_for_sync(bus, seconds, log=log):
        raise EpError(
            "在 %.0f s 内没有收到 bootloader 的 SYNC ACK。检查接线/通道/适配器；"
            "--bitrate/--fd 只用于连 App（bootloader 固定 500 kbit/s）；"
            "板子还必须在这段等待里断电重启过（bootloader 只在复位后 200 ms 内接受 "
            "SYNC）" % seconds)


def _upgrade_on_bus(args, kwargs, options, log, bus):
    erase, pages, go_addr = options
    return ota.upgrade(args.firmware, bus=bus, addr=args.addr, erase=erase,
                       pages=pages, chunk_size=args.chunk_size,
                       verify=not args.no_verify, go_addr=go_addr,
                       timeout=kwargs["timeout"],
                       erase_timeout=args.erase_timeout, log=log)


def _report_result(args, kwargs, result, before):
    print("升级完成：%d 字节，擦除页 %s，回读校验 %s，耗时 %.1f s"
          % (result["bytes"], result["pages"],
             "通过" if result["verified"] else "跳过", result["elapsed"]))
    if result["go_addr"] is None:
        print("未跳转（--go-addr 0）：设备停在 bootloader，断电重启即回到 App。")
        return 0
    if args.no_check:
        return 0
    return 0 if _post_flash_check(kwargs, before) else 1


def cmd_flash(args):
    if _get(args, "port", None) or _get(args, "usb", False):
        raise EpError("flash 只走 CAN/OpenBootloader 协议：--port/--usb 是 App 的"
                      "CDC endpoint / vendor 帧，不能用于升级。USB-CDC 升级请用"
                      "默认的 --interface slcan --channel COMx（bootloader 的 CDC "
                      "内部是 SLCAN 虚拟 CAN），或外部 CANable/PCAN")
    options = _upgrade_options(args)
    log = _flash_log
    kwargs = _flash_kwargs(args)
    _socketcan_guard(args, kwargs, firmware=args.firmware)

    before = {}
    entered = False
    if not args.no_enter:
        device = None
        try:
            device = connect(fetch=True, **kwargs)
        except EpError as error:
            # 多半是上一次升级失败后设备停在 bootloader / 从坏镜像启动。
            # 直接按 bootloader 模式继续，不然用户会以为只能上 J-Link。
            print("连不上 App（%s）——按“设备停在 bootloader”继续"
                  % str(error).splitlines()[0], flush=True)
        if device is not None:
            try:
                info = device.info()
                before["prefs_sequence"] = info.get("prefs_sequence")
                before["fw"] = tuple(info.get("fw_version_" + key)
                                     for key in ("major", "minor", "revision"))
                print("设备   : %s  serial=%s  can_id=%s"
                      % (device.describe(), info.get("serial_number"),
                         info.get("can_id")))
                print("当前   : fw=%s  prefs_sequence=%s"
                      % (_firmware_text(info), info.get("prefs_sequence")))
                ota.enter_bootloader(device, log=log)
                entered = True
            finally:
                # App 应答后还要 ~0.5 s 才复位：先关掉 App 速率的适配器，再等它停住。
                # 不要在 500 kbit/s 和 App 速率之间来回切（会把 FDCAN 打进 bus-off）。
                device.close()
            time.sleep(ota.RESET_SETTLE)

    # 没进过 App（--no-enter 或刚失败过）时，默认多等一会儿：板子可能停在
    # bootloader，也可能从坏镜像启动、只在复位后 200 ms 内接受 SYNC。
    wait = args.wait
    if wait is None:
        wait = 0.0 if entered else ota.RECOVERY_WAIT
        if not entered:
            print("若设备是从坏镜像启动的，请现在给板子上电/复位（最多等 %.0f s）"
                  % wait, flush=True)

    if entered and kwargs["interface"] == "slcan":
        # App→bootloader 复位后 USB-CDC 的 COM 口会短暂消失，重新枚举后
        # 才回来（同一 VID/PID/序列号 => 同一 COM 口号）。不要只开一次：
        # 等它回来并直接做 SYNC 探测，避免把旧的 App 句柄交给 upgrade()。
        seconds = args.wait if args.wait is not None else 5.0
        try:
            bus, used_channel = ota.open_bootloader_bus_wait(
                kwargs["interface"], kwargs["channel"], kwargs["tty_baudrate"],
                seconds, timeout=kwargs["timeout"], log=log)
        except EpError as error:
            print("错误: %s" % error, file=sys.stderr)
            _recovery_hint(kwargs, args.firmware)
            return 2
        kwargs["channel"] = used_channel
        wait = 0.0      # open_bootloader_bus_wait() 已经完成 SYNC
    else:
        bus = ota.open_bootloader_bus(kwargs["interface"], kwargs["channel"],
                                      kwargs["tty_baudrate"], log=log)
    try:
        try:
            if wait > 0:
                _wait_for_bootloader(bus, wait, log)
            result = _upgrade_on_bus(args, kwargs, options, log, bus)
        except EpError as error:
            print("错误: %s" % error, file=sys.stderr)
            _recovery_hint(kwargs, args.firmware)
            return 2
    finally:
        bus.close()
    return _report_result(args, kwargs, result, before)


def cmd_recover(args):
    """变砖恢复：不连 App，直接按 500 kbit/s 持续发 SYNC，可选随即刷机。"""
    if _get(args, "port", None) or _get(args, "usb", False):
        raise EpError("recover 只走 CAN/OpenBootloader 协议：--port/--usb 不能用。"
                      "USB-CDC 升级请用默认的 --interface slcan --channel COMx，"
                      "或外部 CANable/PCAN")
    options = _upgrade_options(args)
    log = _flash_log
    kwargs = _flash_connection_kwargs(args)
    if kwargs["interface"] == "slcan":
        # 允许 --channel 未指定：bootloader 还在上电/枚举时先等等这个
        # SLCAN COM 口出现，出现后再按 500 kbit/s 打开并握手。
        if args.channel:
            kwargs["channel"] = args.channel
        print("恢复模式：等待 SLCAN 串口出现并按 500 kbit/s 握手；"
              "请在此期间给板子上电/复位。", flush=True)
        try:
            bus, used_channel = ota.open_bootloader_bus_wait(
                kwargs["interface"], kwargs["channel"], kwargs["tty_baudrate"],
                args.wait, timeout=kwargs["timeout"], log=log)
        except EpError as error:
            print("错误: %s" % error, file=sys.stderr)
            _recovery_hint(kwargs, args.firmware)
            return 2
        kwargs["channel"] = used_channel
        synced = True
    else:
        kwargs = _flash_kwargs(args)
        print("恢复模式：适配器直接按 bootloader 的 500 kbit/s 打开（不连 App）。",
              flush=True)
        bus = ota.open_bootloader_bus(kwargs["interface"], kwargs["channel"],
                                      kwargs["tty_baudrate"], log=log)
        synced = False
    try:
        if not synced:
            print("请在提示时给板子上电/复位（bootloader 每次复位只有 200 ms 握手窗口）。",
                  flush=True)
            try:
                _wait_for_bootloader(bus, args.wait, log)
            except EpError as error:
                print("错误: %s" % error, file=sys.stderr)
                _recovery_hint(kwargs, args.firmware)
                return 2
        if args.firmware is None:
            print("bootloader 已接管。接着用 `rmc flash <固件> --no-enter`"
                  "（或 `rmc recover <固件>`）写入；设备不会自己跳回 App。")
            return 0
        try:
            result = _upgrade_on_bus(args, kwargs, options, log, bus)
        except EpError as error:
            print("错误: %s" % error, file=sys.stderr)
            _recovery_hint(kwargs, args.firmware)
            return 2
    finally:
        bus.close()
    return _report_result(args, kwargs, result, {})


# --------------------------------------------------------------------------
# main
# --------------------------------------------------------------------------


def main(argv=None):
    parser = build_parser()
    args = parser.parse_args(argv)
    cmd = getattr(args, "cmd", None) or "shell"

    if cmd == "version":
        return cmd_version()
    if cmd == "shell":
        return cmd_shell(args)
    if cmd == "scan":
        try:
            return cmd_scan(args)
        except EpError as e:
            print("错误: %s" % e, file=sys.stderr)
            return 2
    if cmd == "bench":
        # bench 自己开总线（实时层要独占 recv），所以不走 _open_device
        try:
            return cmd_bench(args)
        except EpError as e:
            print("错误: %s" % e, file=sys.stderr)
            return 2
        except KeyboardInterrupt:
            return 0
    if cmd == "flash":
        # flash 要在 App 速率 / bootloader 500 kbit/s 之间换总线，也不走 _open_device
        try:
            return cmd_flash(args)
        except EpError as e:
            print("错误: %s" % e, file=sys.stderr)
            return 2
        except KeyboardInterrupt:
            return 0
    if cmd == "recover":
        try:
            return cmd_recover(args)
        except EpError as e:
            print("错误: %s" % e, file=sys.stderr)
            return 2
        except KeyboardInterrupt:
            return 0

    # 恢复出厂是破坏性操作：没带 --yes 时先打印警告，连设备都不打开。
    # legacy/canopen 与 bootloader 路径也不需要 endpoint 描述符。
    if cmd in ("factory-reset", "erase-config", "reset-config"):
        try:
            if (not getattr(args, "yes", False)
                    or _get(args, "protocol", "cyberbeast") != "cyberbeast"
                    or getattr(args, "bootloader", False)):
                return cmd_factory_reset(None, args)
            if (cmd != "reset-config"
                    and not (getattr(args, "defaults", False)
                             or getattr(args, "reset_defaults", False))
                    and _get(args, "interface", DEFAULT_CAN_INTERFACE) == "socketcan"):
                # socketcan 的速率归内核管：App 与 bootloader 不能一条命令切换，
                # 在打开设备之前就拒绝（和 rmc flash 一致）。
                _socketcan_guard(args, _flash_kwargs(args),
                                 subcommand="erase-config")
        except EpError as error:
            print("错误: %s" % error, file=sys.stderr)
            return 2
        except KeyboardInterrupt:
            return 0

    dev = None
    try:
        # probe 必须先能监听/诊断，不能被“描述符读取失败”挡在门外
        try:
            dev = _open_device(args, fetch=(cmd != "probe"))
        except EpError as error:
            # 恢复出厂还留着 bootloader 后路：连不上 App 就按"停在 bootloader"继续。
            if (cmd in ("factory-reset", "erase-config")
                    and getattr(args, "yes", False)
                    and _get(args, "protocol", "cyberbeast") == "cyberbeast"
                    and not (getattr(args, "defaults", False)
                             or getattr(args, "reset_defaults", False))):
                print("连不上 App（%s）——按“设备停在 bootloader”继续"
                      % str(error).splitlines()[0], flush=True)
                return cmd_factory_reset(None, args)
            raise
        handlers = {
            "tree": cmd_tree,
            "dump": cmd_dump,
            "descriptor": cmd_descriptor,
            "get": cmd_get,
            "set": cmd_set,
            "call": cmd_call,
            "monitor": cmd_monitor,
            "probe": cmd_probe,
            "backup": cmd_backup,
            "restore": cmd_restore,
            "factory-reset": cmd_factory_reset,
            "erase-config": cmd_factory_reset,
            "reset-config": cmd_factory_reset,
            "liveplotter": cmd_liveplotter,
            "motion": cmd_motion,
        }
        handler = handlers.get(cmd)
        if handler is None:
            print("未知子命令: %s" % cmd, file=sys.stderr)
            return 2
        return handler(dev, args)
    except EpError as e:
        print("错误: %s" % e, file=sys.stderr)
        return 2
    except KeyboardInterrupt:
        return 0
    finally:
        if dev is not None:
            try:
                dev.close()
            except Exception:
                pass


if __name__ == "__main__":
    sys.exit(main())
