"""CLI 与 shell 共用的操作：scan / probe / monitor。"""

import sys
import time

from .canopen import CanopenLink
from .errors import EpError
from .format import format_value
from .legacy import LegacyLink
from .protocol import CAN_MSG_NAMES
from .transport.can import CanLink


def _open_link(protocol, kwargs):
    kwargs = dict(kwargs)
    kwargs.pop("protocol", None)
    if protocol == "legacy":
        from .legacy import LegacyLink
        for key in ("fd", "data_bitrate", "master_id"):
            kwargs.pop(key, None)
        return LegacyLink(**kwargs)
    if protocol == "canopen":
        from .canopen import CanopenLink
        for key in ("fd", "data_bitrate", "master_id"):
            kwargs.pop(key, None)
        return CanopenLink(**kwargs)
    return CanLink(**kwargs)


def scan(seconds=2.0, protocol="cyberbeast", **can_kwargs):
    """只听不发：统计总线上的 (source, msgtype) 帧数。

    返回 {source: {msgtype: count}}。不发帧，所以不会把设备打进 bus-off。
    LEGACY 没有广播帧，只能主动探配置的节点（会发一帧 READ_VARS）。
    """
    kwargs = dict(can_kwargs)
    node_id = kwargs.get("node_id", 1)
    link = _open_link(protocol, kwargs)
    try:
        if protocol == "legacy":
            from .legacy import probe
            version = probe(link.bus, node_id, timeout=min(0.5, seconds))
            if version is None:
                return {}
            return {node_id: {"version": version}}
        counts = link.sniff(seconds)
    finally:
        link.close()
    by_source = {}
    for (src, msgtype), n in counts.items():
        by_source.setdefault(src, {})[msgtype] = n
    return by_source


def print_scan(by_source, node_id=None, protocol="cyberbeast"):
    if not by_source:
        print("  一帧都没有。依次检查：")
        print("    1) 接线（CANH/CANL）与两端 120 Ω 终端电阻；")
        print("    2) 速率：Classic 下 --bitrate 必须等于 config.can_baud；"
              "FD 下仲裁域固定 1 Mbit/s（--bitrate 1000000 + --fd），"
              "--data-bitrate 填 config.can_baud；")
        if protocol == "legacy":
            print("    3) 协议：config.can_prot 必须为 0（LEGACY），"
                  "且 --can-id 等于 config.can_id；LEGACY 没有广播帧。")
        elif protocol == "canopen":
            print("    3) 协议：config.can_prot 必须为 2（CANopen），"
                  "且 --can-id 等于节点号；看 0x700+node 心跳。")
        else:
            print("    3) 协议：config.can_prot 必须为 1（CYBERBEAST）；"
                  "旧 11-bit 协议没有 endpoint 访问。")
        return False
    if protocol == "legacy":
        for src in sorted(by_source):
            version = by_source[src].get("version")
            mark = "  ←--can-id" if node_id is not None and src == node_id else ""
            print("  src=%-3d LEGACY 在线，版本 %.2f%s" % (src, version, mark))
        return True
    if protocol == "canopen":
        for src in sorted(by_source):
            total = sum(by_source[src].values())
            mark = "  ←--can-id" if node_id is not None and src == node_id else ""
            detail = "  ".join("%s×%d" % (kind, n)
                               for kind, n in sorted(by_source[src].items()))
            print("  node=%-3d 共 %5d 帧%s\n      %s" % (src, total, mark, detail))
        return True
    for src in sorted(by_source):
        total = sum(by_source[src].values())
        mark = "  ←--can-id" if node_id is not None and src == node_id else ""
        detail = "  ".join("%s(0x%02X)×%d" % (CAN_MSG_NAMES.get(mt, "?"), mt, n)
                           for mt, n in sorted(by_source[src].items()))
        print("  src=%-3d 共 %5d 帧%s\n      %s" % (src, total, mark, detail))
    if node_id is not None and node_id not in by_source:
        print("  ⚠ 没有来自节点 %d 的帧：如果有别的 src 在发心跳，"
              "用 --can-id 指定它；" % node_id)
        print("    也可能是另一个主站在抢应答（同一总线只允许一个主站）。")
    return True


def probe(device, seconds=2.0):
    """先只听（看总线上谁在发帧），再试读描述符。返回是否成功。"""
    link = device.link
    if not getattr(link, "is_can", False):
        raise EpError("probe 只在 --can 下可用")
    protocol = ("legacy" if isinstance(link, LegacyLink) else
                "canopen" if isinstance(link, CanopenLink) else "cyberbeast")
    if protocol == "cyberbeast":
        print("监听 %.1f s（%s；节点 --can-id=%d，本机 --master-id=0x%02X）"
              % (seconds, link.describe(), link.node_id, link.master_id))
    else:
        print("监听 %.1f s（%s）" % (seconds, link.describe()))
    if protocol == "legacy":
        from .legacy import VAR_MODE, read_vars
        try:
            version, mode = read_vars(link.bus, link.node_id, 22, VAR_MODE,
                                      timeout=max(seconds, 0.5))
            print("  LEGACY 在线：版本 %.2f，模式 %d" % (version, int(round(mode))))
        except EpError as error:
            print("  %s" % error)
            return False
        by_source = {link.node_id: {"version": version}}
    else:
        counts = link.sniff(seconds)
        by_source = {}
        for (src, msgtype), n in counts.items():
            by_source.setdefault(src, {})[msgtype] = n
        if protocol == "canopen" and not by_source:
            print("  没有心跳；再用 SDO 探一次 0x1000……")
            if not link.probe(timeout=max(seconds, 0.5)):
                print("  SDO 也没有应答（检查节点号/波特率/接线）。")
                return False
            by_source = {link.node_id: {"sdo": 1}}
    if not print_scan(by_source, link.node_id, protocol=protocol):
        return False
    try:
        desc = device.fetch_descriptor()
    except EpError as e:
        print("  描述符请求失败：%s" % e)
        return False
    print("  描述符 OK：%d 个 endpoint，CRC16=0x%04X" % (len(desc), device.json_crc))
    for name in ("system.fw_version_major", "system.prefs_loaded"):
        if name in device.by_name:
            try:
                print("  %-28s %s" % (name, format_value(device.read(name))))
            except EpError as error:
                print("  %-28s <错误: %s>" % (name, error))
    return True


def monitor(device, names, rate=10.0, count=None, out=None):
    """周期读取若干参数；Ctrl-C 退出。names 可以是字符串或代理节点。"""
    from .proxy import resolve

    out = out or sys.stdout
    names = [resolve(device, n) for n in names]
    if not device.descriptor:
        device.fetch_descriptor()
    period = 1.0 / rate if rate > 0 else 0.0
    rows = 0
    try:
        while count is None or rows < count:
            start = time.time()
            row = ["%-24s %s" % (name, format_value(device.read(name))) for name in names]
            print("  ".join(row), file=out, flush=True)
            rows += 1
            if count is not None and rows >= count:
                break
            remaining = period - (time.time() - start)
            if remaining > 0:
                time.sleep(remaining)
    except KeyboardInterrupt:
        pass
    return rows


watch = monitor
