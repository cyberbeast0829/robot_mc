"""恢复出厂命令/动作的回归测试（不需要硬件）。"""

import can
import pytest

from fake_device import PARAMS, FakeDevice, MemoryLink
from rmc import cli, reset
from rmc.device import Device
from rmc.errors import EpError


def _memory_device(params=PARAMS):
    dev = Device(link=MemoryLink(params))
    dev.fetch_descriptor()
    return dev


def _quiet(*_args, **_kwargs):
    pass


def test_erase_action_clears_flash_state():
    dev = _memory_device()
    dev.call("action.erase_config")
    assert dev.read("system.prefs_loaded") is False
    assert dev.read("system.prefs_sequence") == 0
    reset._check_defaults(dev, "erase", log=_quiet)


def test_reset_action_writes_defaults():
    dev = _memory_device()
    before = int(dev.read("system.prefs_sequence"))
    dev.call("action.reset_config")
    assert dev.read("system.prefs_loaded") is True
    assert int(dev.read("system.prefs_sequence")) == before + 1
    reset._check_defaults(dev, "defaults", log=_quiet)


def test_factory_reset_refuses_when_gate_drive_on():
    dev = _memory_device()
    dev.link.values[19] = True
    with pytest.raises(EpError, match="门极"):
        reset.factory_reset(dev, mode="erase", verify=False, log=_quiet)


def test_factory_reset_reports_missing_endpoint():
    params = {ep: info for ep, info in PARAMS.items()
              if info[0] != "action.erase_config"}
    dev = _memory_device(params)
    with pytest.raises(EpError, match="action.erase_config"):
        reset.factory_reset(dev, mode="erase", verify=False, log=_quiet)


def test_cli_requires_yes_without_opening_a_bus():
    # --channel 故意给一个不存在的名字：没有 --yes 时不应该尝试打开它
    assert cli.main(["erase-config", "--interface", "virtual",
                     "--channel", "rmc_never_opened"]) == 2


def test_cli_erase_config_calls_action():
    channel = "rmc_factory_reset_cli"
    bus = can.Bus(interface="virtual", channel=channel)
    fake = FakeDevice(bus, False).start()
    try:
        rc = cli.main(["erase-config", "--yes", "--no-verify",
                       "--interface", "virtual", "--channel", channel,
                       "--can-id", "1", "--timeout", "0.5"])
        assert rc == 0
        assert "erase_config" in fake.actions
        assert fake.values[16] is False
        assert fake.values[17] == 0
    finally:
        fake.stop()
        bus.shutdown()
