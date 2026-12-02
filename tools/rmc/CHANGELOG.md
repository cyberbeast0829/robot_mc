# 变更记录

## 0.2.2

- 修复 CAN 多节点发现：设备唯一性改为 `system.serial_number + can_id`，CAN 再
  叠加总线（通道/速率）。两块电机板报告相同 UID 时，不同 `can_id` 仍会显示为两个
  `mN`（此前第二台会被当作重复设备关闭）；只有 serial、can_id 和总线都相同的重复
  枚举才会合并。
- CAN 与 USB 两条链路在 serial + can_id 相同（CAN ID 读不到时退回 UID）且只有
  一台已连接设备时仍会合并。
- 连接信息增加彩色的 `can_id`（与 `serial` 一样：已知为青色、未知为黄色）。

## 0.2.1

- USB 身份改为 CANable 2.0 的 `0x16D0:0x117E`（产品名 `CyberBeast CANable`，
  序列号由芯片 UID 生成）；发现逻辑同时探测旧的 `0x1209:0x4342`，两种 ID 都能用。
- 支持固件 `config.usb_proto=1`（SLCAN）模式：CDC 跑 LAWICEL/CANable ASCII；
  `--port` 在该模式下不可用，工具会提示切回 native 或改用 CAN / `--usb`。
- shell 启动减少误导性警告：显式 `--interface/--channel` 时不再扫 USB；已连接
  设备后，CDC 超时/端口占用、未装 WinUSB 的 vendor 二次发现失败不再逐条报警，
  需要完整错误时加 `-v`。主动探测已作为 CAN 通道打开的串口会被跳过。

## 0.2.0

- 新增 `rmc.realtime`：CYBERBEAST 帧级实时层（MIT/CSP/CSV/TORQUE/CURRENT 编解码、
  心跳解析、单读线程 + SDO 分流）与 `ServoLoop`（目标插值 + keepalive，供 30 Hz
  策略循环驱动 100 Hz 伺服）。`CyberBeastMaster.bus_view` 可直接注入 `CanLink`，
  同一物理总线同时跑 SDO 与控制帧。
- 新增 `rmc bench`：单关节台架，一条命令完成描述符/限幅检查、使能、
  正弦/阶跃/保持、时延与丢帧统计（`--enable` 才会动电机）。
- 新增 `tests/test_realtime.py`（位级对照 + 假总线时序，无需硬件/python-can）。
- 真机加固：SDO 应答按节点分流（`master.view_for(node)`，多轴不再互吃应答）；
  `ServoLoop.set_target/seed` 与 `CanLink` 路径拒绝 NaN/Inf 目标；SDO 队列默认
  加大到 8192，避免整份 JSON 描述符流式下发时的溢出丢弃。
- 全局 SDO 队列改为按需启用：多轴用 `view_for()` 时不再给每条帧多存一份，
  `frames_dropped` 不再虚高。

## 0.1.1

- 交互 shell 持续监测设备链路；断连时提示并保留 `mN` 名称，设备重新出现时自动恢复并显示连接信息。
- 连接信息显示完整固件版本（含 `fw_version_unreleased`）和硬件版本。

## 0.1.0

首个版本，替代 `tools/mc_ep.py`：

- CAN（CYBERBEAST）优先：slcan/CANable（含 FD）、PCAN、SocketCAN、gs_usb 等
  python-can 后端；保留 `--port`（CDC）与 `--usb`（vendor interface）给开发/台架板。
- `rmc` 交互 shell（IPython）：`dev.config.i_max` 读、赋值写、`dev.action.save()` 执行，
  `dev.<TAB>` 补全。
- 子命令：`tree/dump/descriptor/get/set/call/monitor/probe/scan/backup/restore/
  liveplotter`。
- 库入口：`from rmc import connect`，属性树、`backup()/restore()`、`info()`。
- 与 `tools/mc_ep.py` 的 Device/常量/`EpError` 接口兼容（`mc_ep.py` 已成为转发 shim）。
- 不接硬件的跨进程端到端测试：`tests/sim_device.py`（python-can `udp_multicast`，
  需要 `msgpack`），可用 `rmc --interface udp_multicast --channel 239.74.163.10:28700`
  完整验证 CLI / shell / backup / shim。
