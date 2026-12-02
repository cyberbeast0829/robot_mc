"""插件测试：不需要 CAN 硬件。

    cd tools/lerobot_robot_cyberbeast && python -m pytest tests -q
    # 或者没有 pytest 时：
    python tests/test_plugin.py
"""

import time

import pytest

from lerobot.motors import Motor
from lerobot.robots.config import RobotConfig

from lerobot_robot_cyberbeast import CyberBeastArm, CyberBeastArmConfig
from lerobot_robot_cyberbeast.bus import (
    GOAL_POSITION, PRESENT_POSITION, PRESENT_VELOCITY, CyberBeastBus,
)


def make_robot(**kwargs):
    cfg = CyberBeastArmConfig(simulate=True, node_ids={"joint1": 1}, **kwargs)
    return CyberBeastArm(cfg)


def test_config_registered():
    assert RobotConfig.get_choice_class("cyberbeast_arm") is CyberBeastArmConfig


def test_features_offline():
    """observation_features/action_features 必须在未连接时可构造。"""
    robot = make_robot()
    assert robot.action_features == {"joint1.pos": float}
    feats = robot.observation_features
    assert feats["joint1.pos"] is float
    assert feats["joint1.vel"] is float
    assert not robot.is_connected


def test_sim_connect_and_observation():
    robot = make_robot()
    robot.connect(calibrate=True)
    try:
        assert robot.is_connected
        assert robot.is_calibrated
        obs = robot.get_observation()
        assert set(obs) == {"joint1.pos", "joint1.vel"}
        assert obs["joint1.pos"] == pytest.approx(0.0, abs=1e-6)
    finally:
        robot.disconnect()
    assert not robot.is_connected


def test_send_action_clamps_relative_target():
    robot = make_robot(max_relative_target=0.1)
    robot.connect(calibrate=True)
    try:
        applied = robot.send_action({"joint1.pos": 1.0})
        # 起始 0，限幅 0.1 rad
        assert applied["joint1.pos"] == pytest.approx(0.1, abs=1e-3)
        # 返回的是实际下发值，不是入参
        assert applied["joint1.pos"] != pytest.approx(1.0, abs=1e-3)
    finally:
        robot.disconnect()


def test_send_action_without_limit():
    robot = make_robot(max_relative_target=None)
    robot.connect(calibrate=True)
    try:
        applied = robot.send_action({"joint1.pos": 2.0})
        assert applied["joint1.pos"] == pytest.approx(2.0)
    finally:
        robot.disconnect()


def test_sim_moves_toward_target():
    robot = make_robot(max_relative_target=None)
    robot.connect(calibrate=True)
    try:
        robot.send_action({"joint1.pos": 0.5})
        time.sleep(0.3)
        pos = robot.get_observation()["joint1.pos"]
        assert pos > 0.05, "仿真关节没有朝目标运动"
    finally:
        robot.disconnect()


def test_degrees_mode_roundtrip():
    robot = make_robot(use_degrees=True, max_relative_target=None)
    robot.connect(calibrate=True)
    try:
        applied = robot.send_action({"joint1.pos": 30.0})
        assert applied["joint1.pos"] == pytest.approx(30.0)
        obs = robot.get_observation()
        assert obs["joint1.pos"] == pytest.approx(0.0, abs=0.1)  # 还没动
    finally:
        robot.disconnect()


class _FakeMaster(object):
    """只实现 CyberBeastBus 读路径需要的方法。"""

    def __init__(self):
        self._states = {1: {"pos": 0.25, "vel": -1.5, "current": 2.0,
                            "mot_temp": 41.0, "err": 0}}
        self.gear_ratio = 9.0

    def state(self, node):
        return dict(self._states.get(node, {}))

    def state_age(self, node):
        return 0.01 if node in self._states else None

    def set_ranges(self, ranges, node=None):
        self.ranges = ranges


class _FakeLoop(object):
    def __init__(self):
        self.targets = {}

    def set_target(self, name, pos, **kwargs):
        self.targets[name] = pos


def test_bus_maps_state_to_lerobot_names():
    cfg = CyberBeastArmConfig(simulate=False, node_ids={"joint1": 1},
                              direction={"joint1": -1})
    bus = CyberBeastBus(cfg)
    bus._master = _FakeMaster()
    bus._loop = _FakeLoop()

    assert bus.sync_read(PRESENT_POSITION) == {"joint1": -0.25}   # 方向取反
    assert bus.sync_read(PRESENT_VELOCITY) == {"joint1": 1.5}
    # 写目标同样要按方向翻回去
    bus.sync_write(GOAL_POSITION, {"joint1": 0.5})
    assert bus._loop.targets == {"joint1": -0.5}


def test_feature_order_matches_dataset_layout():
    """多轴时 observation.state 的顺序是"先所有 pos，再所有 vel"。

    这个顺序一旦变了，已经录好的数据集就全错位（我们的第一次分析就踩过：
    把 state[:,1] 当成 j1.vel，其实它是 j2.pos）。所以锁死它。
    """
    cfg = CyberBeastArmConfig(simulate=True,
                              node_ids={"joint1": 1, "joint2": 2})
    robot = CyberBeastArm(cfg)
    assert list(robot.observation_features) == [
        "joint1.pos", "joint2.pos", "joint1.vel", "joint2.vel"]
    assert list(robot.action_features) == ["joint1.pos", "joint2.pos"]
    assert list(robot.get_observation()) == [
        "joint1.pos", "joint1.vel", "joint2.pos", "joint2.vel"]


def test_motor_objects_follow_node_ids():
    cfg = CyberBeastArmConfig(node_ids={"a": 3, "b": 4})
    bus = CyberBeastBus(cfg)
    assert isinstance(bus.motors["a"], Motor)
    assert bus.motors["a"].id == 3
    assert bus.motors["b"].id == 4


class _StubDevice(object):
    def __init__(self, position):
        self.position = position

    def read(self, name):
        assert name == "telemetry.position"
        return self.position


def test_bus_falls_back_to_sdo_when_cache_empty():
    """刚连上时缓存是空的：位置必须退化到 SDO，绝不能把 NaN 交给上层。"""
    cfg = CyberBeastArmConfig(node_ids={"joint1": 1})
    bus = CyberBeastBus(cfg)
    bus._master = _FakeMaster()
    bus._master._states = {}                    # 还没收到任何控制帧
    bus._devices = {"joint1": _StubDevice(1.25)}
    value = bus.sync_read(PRESENT_POSITION)["joint1"]
    assert value == pytest.approx(1.25)
    assert value == value


def test_bus_rejects_nan_target():
    cfg = CyberBeastArmConfig(node_ids={"joint1": 1})
    bus = CyberBeastBus(cfg)
    bus._master = _FakeMaster()
    bus._loop = _FakeLoop()
    with pytest.raises(ValueError):
        bus.write(GOAL_POSITION, "joint1", float("nan"))
    with pytest.raises(ValueError):
        bus.write(GOAL_POSITION, "joint1", float("inf"))


def test_send_action_rejects_nan_goal():
    robot = make_robot()
    robot.connect(calibrate=True)
    try:
        with pytest.raises(ValueError):
            robot.send_action({"joint1.pos": float("nan")})
    finally:
        robot.disconnect()


def test_teleops_registered_and_bounded():
    import tempfile
    from pathlib import Path

    from lerobot.teleoperators.config import TeleoperatorConfig

    from lerobot_robot_cyberbeast.teleop import (
        CyberBeastKeyboardTeleop, CyberBeastKeyboardTeleopConfig,
        CyberBeastScriptTeleop, CyberBeastScriptTeleopConfig,
    )

    # Teleoperator 基类会 mkdir(calibration_dir)，默认是 ~/.cache/huggingface；
    # 测试里显式给一个临时目录，不依赖用户 profile 的写权限。
    tmp = tempfile.mkdtemp(prefix="cbt-")

    assert (TeleoperatorConfig.get_choice_class("cyberbeast_script")
            is CyberBeastScriptTeleopConfig)
    assert (TeleoperatorConfig.get_choice_class("cyberbeast_keyboard")
            is CyberBeastKeyboardTeleopConfig)

    # 脚本遥控端的输出必须落在 ±amplitude 内，且与机器人 action_features 同构
    teleop = CyberBeastScriptTeleop(
        CyberBeastScriptTeleopConfig(amplitude=0.2, period_s=1.0,
                                     calibration_dir=Path(tmp)))
    teleop.connect()
    try:
        actions = [teleop.get_action() for _ in range(30)]
        assert all(set(a) == {"joint1.pos"} for a in actions)
        assert all(abs(a["joint1.pos"]) <= 0.2 + 1e-9 for a in actions)
    finally:
        teleop.disconnect()

    # 多轴：两个关节、错相，键必须齐全（数据集 action 维度靠它）
    multi = CyberBeastScriptTeleop(
        CyberBeastScriptTeleopConfig(joints=["joint1", "joint2"],
                                     amplitude=0.05, period_s=2.0,
                                     phase_offset_s=0.5,
                                     calibration_dir=Path(tmp)))
    actions = []
    for _ in range(12):
        actions.append(multi.get_action())
        time.sleep(0.06)
    assert all(set(a) == {"joint1.pos", "joint2.pos"} for a in actions)
    assert all(abs(a[k]) <= 0.05 + 1e-9 for a in actions for k in a)
    # 错相生效：同一时刻两轴目标不同
    assert any(abs(a["joint1.pos"] - a["joint2.pos"]) > 1e-6 for a in actions)

    # 键盘遥控端不接硬件也能构造，未按键时停在 start_position
    kb = CyberBeastKeyboardTeleop(
        CyberBeastKeyboardTeleopConfig(start_position=0.1, step=0.01,
                                       calibration_dir=Path(tmp)))
    assert kb.get_action() == {"joint1.pos": 0.1}


def main():
    tests = [(n, o) for n, o in sorted(globals().items())
             if n.startswith("test_") and callable(o)]
    failed = 0
    for name, fn in tests:
        try:
            fn()
        except Exception as exc:
            failed += 1
            print("FAIL %-42s %s: %s" % (name, type(exc).__name__, exc))
        else:
            print("ok   %s" % name)
    print("\n%d/%d passed" % (len(tests) - failed, len(tests)))
    return 1 if failed else 0


if __name__ == "__main__":
    import sys
    sys.exit(main())
