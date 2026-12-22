"""Shell startup discovery for CAN nodes, CDC ports, and USB vendor interfaces."""

from .device import Device
from .protocol import (
    DEFAULT_CAN_BITRATE, DEFAULT_CAN_DATA_BITRATE, DEFAULT_CAN_INTERFACE,
    DEFAULT_CAN_MASTER_ID, DEFAULT_CAN_NODE_ID, DEFAULT_EP_IN, DEFAULT_EP_OUT,
    DEFAULT_PID, DEFAULT_USB_INTERFACE, DEFAULT_VID, KNOWN_USB_IDS,
)
from .transport.can import CanBusManager
from .transport.fibre import (
    FibreLink, SerialTransport, UsbTransport, _usb_description,
)


def _open_device(link):
    device = Device(link=link)
    try:
        device.fetch_descriptor()
    except Exception:
        device.close()
        raise
    return device


def _can_options(kwargs):
    return {
        "interface": kwargs.get("interface") or DEFAULT_CAN_INTERFACE,
        "channel": kwargs.get("channel"),
        "bitrate": kwargs.get("bitrate", DEFAULT_CAN_BITRATE),
        "fd": kwargs.get("fd", False),
        "data_bitrate": kwargs.get("data_bitrate", DEFAULT_CAN_DATA_BITRATE),
        "master_id": kwargs.get("master_id", DEFAULT_CAN_MASTER_ID),
        "timeout": kwargs.get("timeout", 1.0),
        "tty_baudrate": kwargs.get("tty_baudrate", 115200),
        "protocol": kwargs.get("protocol", "cyberbeast"),
    }


def _discover_can(kwargs, manager, seconds, devices, errors, exclude_nodes=None,
                  include_configured_node=True):
    exclude_nodes = set(exclude_nodes or ())
    options = _can_options(kwargs)
    protocol = options["protocol"]
    configured = int(kwargs.get("node_id", DEFAULT_CAN_NODE_ID))

    if protocol == "legacy":
        # LEGACY 没有广播帧，只能主动探；默认只探配置的节点。
        if not include_configured_node or configured in exclude_nodes:
            return
        try:
            link = manager.link(node_id=configured, **options)
            from .legacy import probe
            version = probe(link.bus, configured, timeout=min(0.5, seconds))
            if version is None:
                return
            devices.append(_open_device(link))
        except Exception as error:
            errors.append("CAN node %d: %s" % (configured, error))
        return

    if protocol == "canopen":
        try:
            listener = manager.link(node_id=configured, **options)
            counts = listener.sniff(seconds)
        except Exception as error:
            errors.append("CAN: %s" % error)
            return
        nodes = {node for (node, kind) in counts
                 if kind in ("heartbeat", "emcy") and 1 <= node <= 127}
        if include_configured_node:
            nodes.add(configured)
        nodes.difference_update(exclude_nodes)
        for node_id in sorted(nodes):
            try:
                link = manager.link(node_id=node_id, **options)
                if not link.probe(timeout=min(0.5, seconds)):
                    continue
                devices.append(_open_device(link))
            except Exception as error:
                errors.append("CAN node %d: %s" % (node_id, error))
        return

    try:
        listener = manager.link(node_id=configured, **options)
        counts = listener.sniff(seconds)
    except Exception as error:
        errors.append("CAN: %s" % error)
        return

    node_messages = {0x25, *range(0x40, 0x4A), 0xC1}
    nodes = {source for (source, msgtype) in counts
             if 1 <= source <= 127 and msgtype in node_messages}
    if include_configured_node:
        nodes.add(configured)
    nodes.difference_update(exclude_nodes)
    for node_id in sorted(nodes):
        try:
            link = manager.link(node_id=node_id, **options)
            devices.append(_open_device(link))
        except Exception as error:
            errors.append("CAN node %d: %s" % (node_id, error))


def _cdc_ports(port=None, vid=DEFAULT_VID, pid=DEFAULT_PID):
    try:
        from serial.tools import list_ports
    except ImportError:
        return []
    if port:
        return [port]
    return sorted(
        entry.device for entry in list_ports.comports()
        if entry.vid == vid and entry.pid == pid
    )


def _usb_devices(vid=DEFAULT_VID, pid=DEFAULT_PID):
    from .transport import fibre

    if fibre.usb is None:
        return []
    return fibre.usb.core.find(
        find_all=True, idVendor=vid, idProduct=pid,
        backend=fibre._usb_backend())


def _probe_ids(kwargs):
    vid = kwargs.get("vid", DEFAULT_VID)
    pid = kwargs.get("pid", DEFAULT_PID)
    ids = [(vid, pid)]
    if (vid, pid) == (DEFAULT_VID, DEFAULT_PID):
        ids.extend(item for item in KNOWN_USB_IDS if item not in ids)
    return ids


def _slcan_mode_hint(error):
    text = str(error).lower()
    if "timeout" in text or "超时" in str(error):
        return ("；如果这是刚升级的 CyberBeast：设备可能处于 SLCAN 模式"
                "（config.usb_proto=1）。用 rmc --usb 或 CAN 把 config.usb_proto "
                "写成 0，action.save + action.reboot 后再试")
    return ""


def _discover_usb(kwargs, devices, errors, port=None, cdc=True, vendor=False,
                  exclude_transports=None):
    exclude_transports = set(exclude_transports or ())
    ids = _probe_ids(kwargs)
    # 已经作为 slcan CAN 通道打开的串口不要当 CDC 再探一次：Windows 会报
    # PermissionError，用户会误以为 USB 出问题了。
    avoid_ports = set()
    if port is None:
        channel = kwargs.get("channel")
        if channel and kwargs.get("interface") in (None, "slcan"):
            avoid_ports.add(str(channel).lower())
    if cdc:
        seen = set()
        for vid, pid in ids:
            for device_port in _cdc_ports(port, vid, pid):
                if device_port in seen:
                    continue
                seen.add(device_port)
                if device_port.lower() in avoid_ports:
                    continue
                if "CDC " + device_port in exclude_transports:
                    continue
                try:
                    io = SerialTransport(device_port, kwargs.get("baud", 115200),
                                         kwargs.get("timeout", 1.0))
                    devices.append(_open_device(FibreLink(io)))
                except Exception as error:
                    errors.append("CDC %s: %s%s" % (device_port, error,
                                                    _slcan_mode_hint(error)))

    if not vendor:
        return
    for vid, pid in ids:
        try:
            usb_devices = _usb_devices(vid, pid)
            if usb_devices is None:
                continue
            for usb_device in usb_devices:
                description = _usb_description(
                    vid, pid, kwargs.get("usb_interface", DEFAULT_USB_INTERFACE),
                    usb_device)
                if description in exclude_transports:
                    continue
                try:
                    io = UsbTransport(
                        vid=vid, pid=pid,
                        interface=kwargs.get("usb_interface", DEFAULT_USB_INTERFACE),
                        ep_out=kwargs.get("ep_out", DEFAULT_EP_OUT),
                        ep_in=kwargs.get("ep_in", DEFAULT_EP_IN),
                        timeout=kwargs.get("timeout", 1.0), device=usb_device)
                    devices.append(_open_device(FibreLink(io)))
                except Exception as error:
                    errors.append("USB vendor: %s" % error)
        except Exception as error:
            errors.append("USB vendor discovery: %s" % error)


def discover_devices(kwargs=None, include_can=True, include_usb=True, port=None,
                     cdc=True, vendor=True, seconds=1.0, can_manager=None,
                     exclude_transports=None, exclude_nodes=None,
                     include_configured_node=True):
    """Return ``(devices, errors)``; CAN discovery is passive plus the configured node."""
    kwargs = dict(kwargs or {})
    devices = []
    errors = []
    if kwargs.get("protocol", "cyberbeast") != "cyberbeast":
        # --protocol 选的是 CAN 上的协议；USB 的 endpoint 树是另一条链路，
        # 混进来会让“CANopen 设备”看起来像 CYBERBEAST。
        include_usb = False
    if include_can:
        _discover_can(kwargs, can_manager or CanBusManager(), seconds, devices, errors,
                      exclude_nodes=exclude_nodes,
                      include_configured_node=include_configured_node)
    if include_usb:
        _discover_usb(kwargs, devices, errors, port=port, cdc=cdc, vendor=vendor,
                      exclude_transports=exclude_transports)
    return devices, errors


__all__ = ["discover_devices"]
