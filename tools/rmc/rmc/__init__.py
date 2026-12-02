"""rmc — robot_mc endpoint 工具与 Python 库（CYBERBEAST CAN 优先）。

库用法：
    from rmc import connect
    with connect(channel="COM3") as dev:
        print(dev.config.i_max)
        dev.config.i_max = 3.5
        dev.action.save()

    from rmc import ota
    ota.upgrade("build/mit_h473.bin", channel="COM3")   # CAN OTA

命令行：`rmc --help`
"""

from . import ota
from .device import Device, connect
from .errors import EpError, NoDescriptorReply, TransportError
from .ota import BootloaderError, enter_bootloader, upgrade
from .realtime import (
    CB_MIT_POS_MAX, CyberBeastMaster, MitRanges, ServoLoop, open_bus,
)
from .version import __version__

__all__ = ["connect", "Device", "EpError", "NoDescriptorReply", "TransportError",
           "CyberBeastMaster", "ServoLoop", "MitRanges", "CB_MIT_POS_MAX",
           "open_bus", "ota", "upgrade", "enter_bootloader", "BootloaderError",
           "__version__"]
