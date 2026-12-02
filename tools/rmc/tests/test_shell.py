"""shell 命名空间（不进入 IPython 主循环）。"""

import time

import pytest

from fake_device import MemoryLink
from rmc.device import Device
from rmc.shell import HELP_TEXT, ShellSession, build_namespace
from rmc.shell import ConnectionMonitor, print_device_status, _print_discovery_errors


def make_session():
    dev = Device(link=MemoryLink())
    dev.fetch_descriptor()
    return ShellSession(dev, {})


def test_connection_monitor_restarts_after_stop(monkeypatch):
    """shell 的 flash() 会暂停再恢复后台发现：stop() 之后 start() 必须真的跑起来。"""
    session = make_session()
    polls = []
    monitor = ConnectionMonitor(session, lambda: {}, interval=0.01)
    monkeypatch.setattr(monitor, "poll_once", lambda: polls.append(1))
    monitor.start()
    time.sleep(0.05)
    monitor.stop()
    first = len(polls)
    assert first >= 1
    monitor.start()
    time.sleep(0.05)
    monitor.stop()
    assert len(polls) > first


def test_secondary_discovery_errors_are_quiet_when_connected(capsys):
    session = make_session()
    errors = [
        "CDC COM12: 等待响应超时",
        "CDC COM7: could not open port 'COM7': PermissionError(13, '拒绝访问。')",
        "USB vendor: 无法打开 USB 设备：Operation not supported",
    ]
    _print_discovery_errors(session, errors, "发现设备时遇到问题: ")
    assert capsys.readouterr().out == ""

    session.verbose = True
    _print_discovery_errors(session, errors, "发现设备时遇到问题: ")
    out = capsys.readouterr().out
    assert "COM12" in out and "COM7" in out and "USB vendor" in out


def test_secondary_discovery_errors_are_full_without_device(capsys):
    session = ShellSession(None, {})
    _print_discovery_errors(session, ["CDC COM12: 等待响应超时"],
                            "发现设备时遇到问题: ")
    assert "等待响应超时" in capsys.readouterr().out


def test_namespace_contains_helpers():
    session = make_session()
    namespace = build_namespace(session, lambda: {})
    assert namespace["m0"] is session.device.root
    assert "dev" not in namespace
    for key in ("help", "info", "tree", "dump", "watch", "monitor", "scan",
                "probe", "backup", "restore", "save", "plot", "connect",
                "disconnect", "devices"):
        assert key in namespace, key
    assert "m0.<TAB>" in HELP_TEXT


def test_no_device_placeholder():
    namespace = build_namespace(ShellSession(None, {}), lambda: {})
    assert "m0" not in namespace
    assert "dev" not in namespace
    assert callable(namespace["connect"])


def test_broken_descriptor_gets_placeholder():
    from rmc.errors import EpError
    from rmc.shell import _NoDevice

    class BrokenLink(MemoryLink):
        def fetch_descriptor(self):
            raise EpError("no descriptor")

    dev = Device(link=BrokenLink())
    namespace = build_namespace(ShellSession(dev, {}), lambda: {})
    assert isinstance(namespace["m0"], _NoDevice)


def test_tree_and_dump(capsys):
    session = make_session()
    namespace = build_namespace(session, lambda: {})
    namespace["tree"]()
    out = capsys.readouterr().out
    assert "[config]" in out
    assert "config.f" in out

    namespace["dump"]()
    out = capsys.readouterr().out
    assert "config.f" in out
    assert "3.5" in out
    assert "action.save" not in out        # function 端点不能“读”


def test_backup_and_save(capsys):
    session = make_session()
    namespace = build_namespace(session, lambda: {})
    data = namespace["backup"]()
    assert set(data["values"]) == {"config.f", "config.b"}

    namespace["save"]()
    assert session.device.link.calls == [("action.save", False)]


def test_watch_accepts_proxy_nodes(capsys):
    session = make_session()
    namespace = build_namespace(session, lambda: {})
    namespace["watch"](namespace["m0"].config.f, rate=0, count=2)
    lines = capsys.readouterr().out.splitlines()
    assert len(lines) == 2
    assert "config.f" in lines[0]
    assert "3.5" in lines[0]


def test_info(capsys):
    session = make_session()
    namespace = build_namespace(session, lambda: {})
    namespace["info"]()
    out = capsys.readouterr().out
    assert "transport" in out
    assert "descriptor_crc" in out
    assert "serial_number" in out
    assert "fw_version_unreleased" in out
    assert "hw_version_variant" in out


def _device_with_serial(serial_number):
    params = dict(MemoryLink().params)
    params[30] = ("system.serial_number", "uint64", "r", serial_number)
    dev = Device(link=MemoryLink(params))
    dev.fetch_descriptor()
    return dev


def _device_with_serial_and_can_id(serial_number, can_id):
    params = dict(MemoryLink().params)
    params[30] = ("system.serial_number", "uint64", "r", serial_number)
    params[23] = ("config.can_id", "int32", "rw", can_id)
    dev = Device(link=MemoryLink(params))
    dev.fetch_descriptor()
    return dev


def test_device_status_colors_serial_and_can_id(capsys):
    print_device_status("m0", _device_with_serial_and_can_id(0xABCDEF, 7))
    output = capsys.readouterr().out
    assert "serial=\x1b[36m0x0000000000ABCDEF" in output
    assert "can_id=\x1b[36m7" in output


def test_serial_number_assigns_stable_names_after_reconnect():
    session = ShellSession(_device_with_serial(0x1234))
    assert list(session.devices) == ["m0"]

    session.disconnect("m0")
    name, reconnected, added = session.register(_device_with_serial(0x1234))
    assert (name, added) == ("m0", True)
    assert reconnected.serial_number_hex == "0x0000000000001234"

    name, second, added = session.register(_device_with_serial(0x5678))
    assert (name, added) == ("m1", True)
    assert list(session.devices) == ["m0", "m1"]


def test_duplicate_serial_is_merged_and_connection_is_colored(capsys):
    session = ShellSession(_device_with_serial(0xABCDEF))
    duplicate = _device_with_serial(0xABCDEF)
    name, existing, added = session.register(duplicate)
    assert (name, added) == ("m0", False)
    assert existing is session.devices["m0"]
    assert list(session.devices) == ["m0"]

    print_device_status(name, existing)
    output = capsys.readouterr().out
    assert "\x1b[" in output
    assert "0x0000000000ABCDEF" in output
    assert "can_id=\x1b[33munknown" in output
    assert "fw=1.2.3.2" in output
    assert "hw=4.2.89" in output


def test_can_and_usb_with_same_serial_and_can_id_are_merged():
    class CanLink(MemoryLink):
        is_can = True
        node_id = 2

        def describe(self):
            return "can test node=2"

    params = dict(MemoryLink().params)
    params[30] = ("system.serial_number", "uint64", "r", 0x1234)
    can = Device(link=CanLink(params))
    can.fetch_descriptor()
    session = ShellSession(can)

    name, existing, added = session.register(
        _device_with_serial_and_can_id(0x1234, 2))
    assert (name, added) == ("m0", False)
    assert existing is can
    assert list(session.devices) == ["m0"]


def test_can_and_usb_with_same_serial_but_different_can_id_are_not_merged():
    class CanLink(MemoryLink):
        is_can = True
        node_id = 2

        def describe(self):
            return "can test node=2"

    params = dict(MemoryLink().params)
    params[30] = ("system.serial_number", "uint64", "r", 0x1234)
    can = Device(link=CanLink(params))
    can.fetch_descriptor()
    session = ShellSession(can)

    name, existing, added = session.register(
        _device_with_serial_and_can_id(0x1234, 3))
    assert (name, added) == ("m1", True)
    assert existing is session.devices["m1"]
    assert list(session.devices) == ["m0", "m1"]


def test_reused_name_does_not_alias_another_can_node():
    """同名复用不能把两个不同 can_id 的设备映射到同一个 mN。"""
    params = dict(MemoryLink().params)
    params[30] = ("system.serial_number", "uint64", "r", 0x1234)

    def make(node_id):
        class CanLink(MemoryLink):
            is_can = True

            def __init__(self):
                super().__init__(params)
                self.node_id = node_id

            def describe(self):
                return "can test"

        device = Device(link=CanLink())
        device.fetch_descriptor()
        return device

    session = ShellSession(make(2))
    assert list(session.devices) == ["m0"]
    session.disconnect("m0")

    name1, first, added1 = session.register(make(1))
    assert (name1, added1) == ("m1", True)
    assert first.can_node_id() == 1

    name2, second, added2 = session.register(make(2))
    assert (name2, added2) == ("m0", True)
    assert second.can_node_id() == 2
    assert set(session.devices) == {"m0", "m1"}


def test_same_serial_and_can_id_on_different_buses_stay_distinct():
    params = dict(MemoryLink().params)
    params[30] = ("system.serial_number", "uint64", "r", 0x1234)

    def make(bus):
        class CanLink(MemoryLink):
            is_can = True
            node_id = 1

            def __init__(self):
                super().__init__(params)

            def describe(self):
                return "can " + bus

        device = Device(link=CanLink())
        device.fetch_descriptor()
        return device

    session = ShellSession(make("A"))
    session.disconnect("m0")

    name_b, bus_b, added_b = session.register(make("B"))
    assert (name_b, added_b) == ("m0", True)
    assert bus_b.describe() == "can B"

    name_a, bus_a, added_a = session.register(make("A"))
    assert (name_a, added_a) == ("m1", True)
    assert bus_a.describe() == "can A"
    assert set(session.devices) == {"m0", "m1"}


def test_missing_serial_uses_transport_identity_and_displays_unknown(capsys):
    params = {ep_id: entry for ep_id, entry in MemoryLink().params.items()
              if ep_id != 30}
    device = Device(link=MemoryLink(params))
    device.fetch_descriptor()
    session = ShellSession(device)
    assert device.serial_number_hex is None

    print_device_status("m0", device)
    output = capsys.readouterr().out
    assert "serial=\x1b[33munknown" in output

    session.disconnect("m0")
    reconnected = Device(link=MemoryLink(params))
    reconnected.fetch_descriptor()
    assert session.register(reconnected)[0] == "m0"


def test_watch_routes_mN_prefixed_names(capsys):
    session = ShellSession(_device_with_serial(0x1234))
    namespace = build_namespace(session, lambda: {})
    namespace["watch"]("m0.config.f", rate=0, count=1)
    output = capsys.readouterr().out
    assert "config.f" in output
    assert "3.5" in output


def test_shell_connect_and_disconnect_update_namespaces(capsys):
    session = ShellSession(_device_with_serial(0x1234))
    user_ns = {}
    namespace = build_namespace(session, lambda: user_ns)
    user_ns.update(namespace)

    second = _device_with_serial(0x5678)
    session.connect = lambda **_kwargs: session.register(second)
    namespace["connect"](node_id=2)
    assert user_ns["m1"] is second.root

    namespace["disconnect"](user_ns["m0"])
    assert "<m0 未连接>" == repr(user_ns["m0"])
    first_reconnected = _device_with_serial(0x1234)
    session.connect = lambda **_kwargs: session.register(first_reconnected)
    namespace["connect"](interface="virtual")
    assert user_ns["m0"] is first_reconnected.root
    capsys.readouterr()


def test_connection_monitor_reports_disconnect_and_reconnect(capsys, monkeypatch):
    class FlakyLink(MemoryLink):
        online = True
        is_can = True
        node_id = 1

        def read_value(self, ep_id, size):
            if not self.online:
                from rmc.errors import EpError
                raise EpError("link down")
            return super().read_value(ep_id, size)

    class Manager:
        closed = 0

        def close(self):
            self.closed += 1

    link = FlakyLink()
    first = Device(link=link)
    first.fetch_descriptor()
    manager = Manager()
    session = ShellSession(first, can_manager=manager)
    user_ns = {"m0": first.root}
    monitor = ConnectionMonitor(session, lambda: user_ns)
    monkeypatch.setattr("rmc.shell.discover_devices", lambda *_a, **_k: ([], []))

    link.online = False
    monitor.poll_once()
    assert list(session.devices) == ["m0"]
    monitor.poll_once()
    assert not session.devices
    assert repr(user_ns["m0"]) == "<m0 未连接>"
    assert manager.closed == 1
    assert "m0 传输已断开" in capsys.readouterr().out

    reconnected = _device_with_serial(0x0123456789ABCDEF)
    monkeypatch.setattr(
        "rmc.shell.discover_devices", lambda *_a, **_k: ([reconnected], []))
    monitor.poll_once()
    assert list(session.devices) == ["m0"]
    assert user_ns["m0"] is reconnected.root
    output = capsys.readouterr().out
    assert "已连接" in output
    assert "fw=1.2.3.2" in output
    assert "hw=4.2.89" in output
