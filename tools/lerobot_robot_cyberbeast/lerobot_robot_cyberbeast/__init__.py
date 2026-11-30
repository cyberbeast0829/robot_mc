"""LeRobot 插件：CyberBeast 关节模组（robot_mc 固件）。

包名必须是 `lerobot_robot_*`（LeRobot 的第三方插件发现只扫这个前缀），
且**发行名 == import 名**，否则 `importlib.metadata` 找不到。

    from lerobot_robot_cyberbeast import CyberBeastArm, CyberBeastArmConfig

    lerobot-record --robot.type=cyberbeast_arm --robot.interface=slcan \
                   --robot.channel=COM7 --robot.node_ids='{"joint1": 1}'
"""

from .config import CyberBeastArmConfig, JointCalibration
from .robot import CyberBeastArm
from .teleop import (
    CyberBeastKeyboardTeleop,
    CyberBeastKeyboardTeleopConfig,
    CyberBeastScriptTeleop,
    CyberBeastScriptTeleopConfig,
)

__all__ = [
    "CyberBeastArm", "CyberBeastArmConfig", "JointCalibration",
    "CyberBeastKeyboardTeleop", "CyberBeastKeyboardTeleopConfig",
    "CyberBeastScriptTeleop", "CyberBeastScriptTeleopConfig",
]
__version__ = "0.1.0"
