# 变更记录

## 0.6.0

- **USB-CDC SLCAN 直接升级（N32 OpenBootloader）**：bootloader 也枚举 CDC-only 的
  SLCAN 虚拟 CAN（沿用 App 的 VID/PID/UID 序列号，Windows 通常是同一个 COM 口）。
  `rmc flash` / `recover` / `erase-config --bootloader` 和交互 shell 在
  App→bootloader 复位后等待同一 COM 重新枚举并反复重试 SYNC
  （`open_bootloader_bus_wait`，flash 进 bootloader 的预算默认 5 s，`recover` 默认 60 s）；
  不再必须用独立 CANable。物理 CAN 后端与旧 bootloader 用法不变。
- **GO 后串口断开的容错**：bootloader 发完 GO 的两帧 ACK 后立即跳 App 并重枚举 USB，
  旧代码在等 `go:start` ACK 时因 COM 句柄失效抛
  `serial.SerialException: ClearCommError failed (PermissionError(13))`。现在
  `SlcanBus.recv()/send()` 把串口异常转成 `SlcanDisconnected(EpError)` 并优雅退出，
  `Bootloader.go()` 把 GO 之后的断开视为已跳转，再由 `_post_flash_check` 重连 App
  判定升级是否真的成功。（bootloader 侧也修了 GO 前未冲 TX 队列的问题，见
  `docs/research/usb_ota.md`。）
- **`--port/--usb` 报错引导**：它们走 App 级接口，不能用于 bootloader 升级，错误
  提示改为指向 `--interface slcan --channel COMx`。`rmc recover` 的 SLCAN 路径
  允许 COM 口暂未出现（上电后才枚举）：先打印等待提示，再循环打开 + SYNC。
- **网页版（`tools/rmc/web`）补齐直连 USB-CDC OTA**：进 bootloader 与 GO 后串口
  断线重枚举时，用 `navigator.serial.getPorts()` 里同 VID/PID 的新 `SerialPort`
  句柄（旧句柄兜底）轮询重开（最多 8 s）；Chrome 在重新枚举后旧句柄会永久
  `open()` 失败，必须换新句柄。GO 后的断开按已跳转处理，成功后自动重连 App
  并重新扫描；独立 CANable 路径不变。
- **网页直连 USB 的 `action.reboot` 自动重连**也补上：等待重启/重连期间暂时摘下
  `onDisconnect`，避免直连 CDC 重枚举时 `store.state.port` 被清空；并检查
  `ctx.reconnect()` 的返回值，不再失败时也显示“已重连”。
- **WebSerial 重新枚举句柄选择更安全**：第一轮先试原来的健康句柄（独立 CANable
  升级后不会被 `getPorts()` 里 VID/PID 相同的控制器 CDC 或其它板抢走），旧句柄
  失败后才使用新发现的句柄；每轮失败候选会还原 `port.serial`。新增对应单测。
- 新增回归测试：bootloader 等待打开/重试 SYNC、缺失 SLCAN 通道解析、GO 断开容错、
  WebSerial 断线重连与 GO 断开容忍。

## 0.5.2

- **修复 N32 bootloader 重复 SYNC 兼容性**：N32 OpenBootloader 在协议已经检测
  并进入命令模式后，再收到 SYNC（ID `0x128` + `0x7F`）会当作未知命令回 NACK；
  `rmc` 现在把这种 NACK 视为“bootloader 已在命令模式”，不再报
  `SYNC 没有拿到 ACK（0x1F）`。修复 App 连不上、`--no-enter` 或
  `rmc recover` 走外层的等待 SYNC 后再进入 `upgrade()` 时的 N32 失败。
- 新增回归测试：连续两次 SYNC 时第二次返回 NACK 仍能继续升级；CLI 的 flash/
  recover/erase-config 回退路径和 shell 路径改用模拟 N32 行为的 fake bootloader。

## 0.5.1

- **恢复出厂不依赖 App**：`rmc erase-config --yes --bootloader`（等价 `--no-enter`）
  通过 OpenBootloader 只擦两页配置（`0x0807C000`/`0x0807E000`）并整页回读确认，
  然后跳回 App；App 连不上（起不来/停在 bootloader）时 `rmc factory-reset --yes`
  也会自动改按 bootloader 继续，配合 `rmc recover --wait 60` 可在没有任何
  endpoint 通道时恢复出厂。
  - `--wait` 在 bootloader 路径是 SYNC 握手秒数（App 路径仍是重启等待，默认 3 s）；
    `--go-addr 0` 留在 bootloader；`--no-verify` 跳过整页回读/自动核对。
  - 只擦 `CONFIG_PAGES`，绝不 mass erase 或碰 bootloader / App 区；bootloader
    若拒绝擦配置页（只允许 App 区），回读校验会明确报错并提示 J-Link 的擦除范围。
  - 擦完按出厂默认（CYBERBEAST / Classic 1 Mbit/s / node 1）重连，核对
    `prefs_loaded=false`、`prefs_sequence=0`、`pre_calibrated=false`、
    `can_id/can_prot/can_baud`；`--no-check` 跳过。socketcan 与 flash 一样分两步，
    `--bootloader` 下擦完跳过自动核对并打印手动命令。
  - 交互 shell 同步提供 `erase_config(yes=True, ...)`。

## 0.5.0

- **LEGACY / CANopen 完整传输**：`--protocol cyberbeast|legacy|canopen` 现在是全局
  连接选项（恢复出厂以外，`tree/dump/get/set/monitor/backup/restore/motion` 也能用）。
  - **LEGACY**：把 `READ_VARS` / `SET_PV` / `SET_GAINS` / `SET_TFF` / `CONTROL` 包装成
    合成 endpoint 描述符，参数名与 CYBERBEAST 对齐（`telemetry.position`、
    `config.i_max`、`command.p_des` …）。`action.motor_mode/idle_mode/zero/
    reset_config/erase_config/reboot` 都有对应帧。`CAN_VAR_VERSION` 只有
    major.minor（没有 revision/unreleased），所以 shell 显示 `1.1.x`，
    不伪造 `1.1.0`；完整版本用 CYBERBEAST/CANopen。
  - **CANopen**：从 `canopen/od.json` 生成 `rmc/canopen_od.py`（`make canopen` /
    `make check` 校验），`od.x<index>.<name>` 暴露整个 OD，常用对象另有
    `config.*` / `telemetry.*` / `cia402.*` / `timing.*` 别名；SDO 支持
    expedited + segmented（读 0x100A 版本字符串、写任意 OD 对象）。派生量
    （位置/速度/转矩/母线/温度）换算成 SI 单位。
  - `action.save/reset_config/erase_config/calibrate/reboot/clear_fault/nmt_start/nmt_stop`
    在 CANopen 下直接走 OD/NMT（`calibrate` = 写 `0x2011:00="CALI"`，先失能）。
- **统一运动命令**：`rmc motion csp|csv|torque|current`，三种协议同一套单位
  （`--position` 输出轴转、`--velocity` 输出轴 RPM、`--torque` 输出轴 N·m、
  `--current` 电机端 A）。不加 `--enable` 只做只读检查；`--csv` 导出采样。
  - CYBERBEAST 走 `CyberBeastMaster` 的 CSP/CSV/TORQUE/CURRENT 帧；
  - LEGACY 新增固件 opcode `0x7/0x8/0x9/0xA`，**所有多字节量统一小端**
    （布局同 CYBERBEAST 同名帧，但 CYBERBEAST 是大端）；
  - CANopen 走 CiA 402 的 RPDO1/2/3 + SYNC（RPDO1 带目标位置、RPDO2 目标速度、
    RPDO3 目标转矩），状态从 TPDO1/2 取。
- **固件**：
  - LEGACY `CONTROL` 新增 `4=reset_config`、`5=erase_config`、`6=reboot`；
    新增 `0x7 POS_CONTROL` / `0x8 VEL_CONTROL` / `0x9 TORQUE_CONTROL` /
    `0xA CURRENT_CONTROL`，解码后复用 CYBERBEAST 的限幅/状态更新。
  - CANopen OD 新增 `0x2000:05 prefs_loaded`、`:06 prefs_sequence`、
    `:07 pre_calibrated`、`:08 gear_ratio`、`:09 max_phase_current`，
    rmc 的参数树因此能读到恢复出厂状态、GR 和 I_MAX。
- **shell**：`scan()` 按当前协议解释（LEGACY 主动探、CANopen 心跳、CYBERBEAST
  消息类型）；`factory_reset()` 在 legacy/canopen 下也会把会话协议切回 CYBERBEAST。
- 测试：新增 `test_legacy_transport.py` / `test_canopen_transport.py`（合成树、
  segmented SDO、CSP RPDO/SYNC、dry-run 不发控制帧），共 147 项。

## 0.4.0

- **恢复出厂**：新增 `rmc factory-reset` / `rmc erase-config` / `rmc reset-config`，
  以及库入口 `rmc.factory_reset(dev, mode="erase"|"defaults")` 和 shell 的
  `factory_reset(...)`。
  - `erase`（默认）：`action.erase_config` 擦掉两页配置（`0x0807C000`/`0x0807E000`），
    回读校验后自动重启；下次上电 `prefs_loaded=false`、`prefs_sequence=0`，
    参数/零点/标定/齿槽表全部回默认，旧固件留下的未知记录也一起清除。
  - `defaults`：`action.reset_config` 把默认值写进 flash（旧行为，`prefs_loaded`
    仍为 true）。
  - 命令要求 `--yes`；执行前检查门极是否使能；动作应答后关闭链路，等待设备
    重启，再按出厂默认（CYBERBEAST / Classic 1 Mbit/s / node 1）重连核对
    `system.prefs_loaded` / `system.prefs_sequence`，并提示重新标定。
  - 三种 CAN 协议都可用：`--protocol cyberbeast`（默认，endpoint 动作）、
    `--protocol legacy`（`CONTROL=2` 停机 + `CONTROL=5/4`）、`--protocol canopen`
    （先读 `0x6041` 失能，再写 `0x2010:00="ERAS"` 或 `0x1011:01="load"`）。
    legacy/canopen 走原始帧，不需要 endpoint 描述符；`--protocol` 目前只在这三个
    恢复出厂命令上提供，完整传输下一版。
- 固件：新增 `preference_writer_erase()`（擦两页 + 回读校验，关中断、喂狗，
  掉电时另一页仍是完整旧块）。

## 0.3.1

- **变砖恢复**：新增 `rmc recover [固件] [--wait S]`（默认 60 s）——不连 App，
  只按 bootloader 的 500 kbit/s 持续发 SYNC（每 ~150 ms 一次，覆盖复位后
  200 ms 的握手窗口），提示时给板子上电/复位；给了固件就直接刷完并跳回 App。
  台架反馈的"升级失败后再也连不上、只能用 J-Link"就是缺这条路径（bootloader
  永远不参与擦写，所以它一直可用）。
- `rmc flash` 健壮性：
  - 连不上 App 时自动改按 bootloader 继续（上次升级失败后的典型状态），不再
    直接报错退出；
  - 写入/回读校验丢帧（例如 `等待 CAN 帧超时（期望 ID 0x000, 0x011）`）会自动
    重新握手并重试当前块，只有 bootloader 彻底不应答才失败；
  - 回读校验块改为 64 字节，减少适配器在长帧突发里丢帧；
  - `--wait` 默认在“没进过 App”时自动等 15 s，失败时打印 `rmc recover` 提示。
- shell `flash()`：进入 bootloader 失败时提示 `flash(fw, enter=False, wait=60)`，
  默认等待规则与 CLI 一致。

## 0.3.0

- 内置 **CAN OTA 固件升级**：`rmc flash FILE` 一条命令完成
  `action.enter_bootloader_mode` → 握手 → 按镜像擦页 → 分块写 → 回读校验 →
  跳回 App → 重新连上核对版本/配置。等价于原来的
  `rmc call action.enter_bootloader_mode` + `tools/blcan.py upgrade` 两步。
  - 库入口 `rmc.ota`：`upgrade()` / `enter_bootloader()` / `wait_for_sync()`，
    以及 `load_firmware()`（.bin/.hex）、`pages_for()`、`validate_image()`。
  - 镜像范围硬校验：低于 `0x08008000`（bootloader）或越过 `0x0807C000`（配置页）
    直接拒绝，不擦不写；`--erase pages` 的手工页表也只接受 App 区页。
  - `.hex` 保留文件内的段地址（不会因空洞把后面 8 字节写偏）；`.bin` 默认加载到
    `0x08008000`，只有显式 `--addr` 才把 `.hex` 合并成连续镜像。
  - 自动处理两个台架坑：进 bootloader 后第一个 erase ACK 超时（重新 SYNC 再擦）、
    App 速率与 bootloader 500 kbit/s 之间不能同时在线（先关 App 总线再开 500k）。
  - `--wait S` 持续重试 SYNC，配合上电/复位做变砖恢复；`--no-enter` 直接刷
    已在 bootloader 里的设备；`--no-verify` / `--erase pages|none` / `--go-addr`
    与原 `blcan.py` 对应。
  - 交互 shell 增加 `flash(...)`（升级期间暂停后台发现并断开共享总线，完成后自动恢复）。
- CAN 传输层支持 11-bit 标准帧：`SlcanBus`/`PyCanBus.send(..., extended=False)`，
  `SlcanBus` 也能解析 `t` 帧（bootloader 用；CYBERBEAST 仍是 29-bit 扩展帧）。
- `rmc flash` 与普通命令一样支持 python-can 的所有后端（slcan/pcan/gs_usb/kvaser/
  vector/…）；socketcan 的速率归内核管，需要先 `ip link set can0 up type can
  bitrate 500000`，App 与 bootloader 速率不同时工具会提示分两步
  （`enter_bootloader_mode` → 改 `ip link` → `flash --no-enter`）。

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
