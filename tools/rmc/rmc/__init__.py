"""rmc — robot_mc endpoint 工具与 Python 库（CYBERBEAST CAN 优先）。

库用法：
    from rmc import connect
    with connect(channel="COM3") as dev:
        print(dev.config.i_max)
        dev.config.i_max = 3.5
        dev.action.save()

    from rmc import ota
    ota.upgrade("build/robot_mc.bin", channel="COM3")   # CAN OTA

    from rmc import factory_reset
    factory_reset(dev, mode="erase")                    # 恢复出厂（擦两页 + 重启）

命令行：`rmc --help`

三种 CAN 协议用 `connect(..., protocol="cyberbeast"|"legacy"|"canopen")`
选择；LEGACY/CANopen 也有合成描述符，`tree/get/set/monitor/backup` 用法相同。
"""

from . import canopen, legacy, motion, ota, reset
from .device import Device, connect
from .errors import EpError, NoDescriptorReply, TransportError
from .ota import BootloaderError, enter_bootloader, upgrade
from .reset import factory_reset
from .realtime import (
    CB_MIT_POS_MAX, CyberBeastMaster, MitRanges, ServoLoop, open_bus,
)
from .version import __version__

__all__ = ["connect", "Device", "EpError", "NoDescriptorReply", "TransportError",
           "CyberBeastMaster", "ServoLoop", "MitRanges", "CB_MIT_POS_MAX",
           "open_bus", "ota", "reset", "factory_reset", "legacy", "canopen", "motion",
           "upgrade", "enter_bootloader", "BootloaderError", "__version__"]
