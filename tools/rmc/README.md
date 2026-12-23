# rmc — robot_mc

CyberBeast 电机控制器（N32 motorcontrol 固件）的**上位机工具 + Python 库**，
功能对标 `odrivetool`，但**以 CAN 为主**（CANable/slcan、PCAN、SocketCAN 等），
并完整替代仓库里的 `tools/mc_ep.py`。

支持固件的三套 CAN 协议：**CYBERBEAST**（默认，29-bit 扩展帧）、**LEGACY**
（11-bit 标准帧）和 **CANopen**（CiA 301/402）。三者都能读参数树、写参数、
执行动作、恢复出厂，并可用 `rmc motion` 走 CSP/CSV。

- PyPI 分发名：**`robotmc`**（`rmc` 这个名字在 PyPI 已被别的项目占用）
- import 名：`rmc`
- 命令：**`rmc`**

> ⚠ `pip install rmc` 会装到别人的包，请始终使用 `pip install robotmc`。

## 安装

```bash
pip install robotmc                 # 基础功能（CAN + shell + 补全）
pip install "robotmc[plot]"         # 另外装 matplotlib（liveplotter）
```

直接使用仓库源码时，在
`tools/rmc` 目录执行 `pip install -e .`，或在仓库根目录执行
`pip install -e tools/rmc`；已经安装了 0.5.2 或更早版本时必须重装/升级后才会生效。

Windows / Linux 都支持。CAN 适配器按后端另需：

| 后端 | 需要 |
|---|---|
| `slcan`（CANable / CandleLight，默认） | 仅 `pyserial`（已在依赖里） |
| `pcan`（PCAN-USB） | 安装 PEAK 的 PCAN-Basic 驱动 |
| `socketcan`（Linux） | 先 `ip link set can0 up type can bitrate 1000000` |
| `cansub`（CSS Electronics CANsub，USB / 以太网） | `pip install python-can-cansub`，无需驱动；`--channel aabbccdd-usb.local@1` |
| `gs_usb` / `kvaser` / `vector` / `ixxat` … | 对应 python-can 后端与厂商驱动 |

## 五分钟上手

```bash
rmc --interface slcan --channel COM3 tree          # Windows：CANable 在 COM3
rmc --interface pcan --channel PCAN_USBBUS1 tree   # PCAN（通道名可省略，默认它）
rmc --interface socketcan --channel can0 tree      # Linux SocketCAN（通道默认 can0）

rmc get config.i_max
rmc set config.i_max 3.5
rmc call action.save
rmc monitor telemetry.i_q telemetry.position --rate 100
```

CAN 出厂参数：**CYBERBEAST 协议、Classic 1 Mbit/s、`config.can_id = 1`**，所以默认值
`--interface slcan --bitrate 1000000 --can-id 1` 对出货板就能用。

CAN FD（`config.can_baud > 1M`）：

```bash
rmc --fd --data-bitrate 5000000 --interface slcan --channel COM3 tree
```

FD 下仲裁域由固件固定在 1 Mbit/s（`--bitrate` 保持 1000000），`--data-bitrate`
填 `config.can_baud`（2M/4M/5M）。5M 需要固件 `config.can_tdc` 自动补偿（默认开）。

## 网页版（`tools/rmc/web`，纯静态）

同一套 CYBERBEAST 协议搬进浏览器：WebSerial 直连 SLCAN 串口（控制器自带的 CDC 口，
或独立的 CANable），零后端、零构建，丢进 Nginx 就能用。适合现场排障、给同事看曲线、
或不方便装 Python 的电脑。

```bash
python tools/rmc/web/serve.py --port 8000
# 浏览器（Chrome/Edge）打开 http://localhost:8000/?demo=1 先看演示模式
```

功能：参数树读写（带中文说明/前置条件/危险动作确认）、遥测监视 + 曲线 + CSV、
CSP/CSV/转矩/电流 + 使能/急停、备份/恢复/恢复出厂、总线扫描与多节点、
CAN OTA + 变砖恢复。界面只有「控制台」（运动 + 监视**并排**，改 `pos_gain`/`i_max`
这类参数**立即生效**、不用失能）与「参数 / 配置」（参数表 + 折叠的备份区）两个标签，
固件 OTA 收在顶栏小按钮里。

⚠ **CSP 的位置是绝对的**（原点由 `action.zero` 决定），实测关节可以离零 70 圈，
所以页面一使能就把目标播种成实测位置，并给 ±1°/±10°/±1 圈的相对点动；
`p_max`/`p_min` 都为 0 表示不限位（界面会明说，不会拿 12.5 rad 冒充行程）。

**只支持 CYBERBEAST**。**新 OpenBootloader（0.6.0 起，USB-CDC SLCAN 虚拟 CAN）
支持网页直连控制器 USB 做 OTA**；旧 bootloader 或只有 CAN 接口时仍用独立适配器。
用途、部署（Nginx/Docker）、限制与排障见 [web/README.md](web/README.md)；
测试 `make hosttest-web`。

## 交互 shell（odrivetool 风格，多设备）

```bash
$ rmc
rmc 0.6.0 — robot_mc endpoint tool (protocol 2)
✓ 已连接 m0 | serial=0x0123456789ABCDEF | fw=1.1.5.0 | hw=4.2.89 | slcan COM3，1000000 bit/s（Classic） | 311 endpoints | CRC 0xE087
m0.<TAB> 补全；输入 help() 查看用法，exit 退出。

>>> m0.config.i_max
12
>>> m0.config.i_max = 3.5
>>> m0.action.save()
>>> m0.telemetry.i_q
-0.1832
>>> connect(node_id=2)             # 同一 CAN 通道上的另一台设备
✓ 已连接 m1 | serial=0xFEDCBA9876543210 | fw=1.0.6.2 | hw=4.2.89 | ...
>>> m1.config.i_max
12
>>> watch("m0.telemetry.position", rate=20)
>>> scan()                      # 只听总线，列出节点和消息
>>> devices()                    # 查看所有已连接设备
>>> disconnect("m0")            # 断开后重连仍恢复 m0 名称
>>> plot("m1.telemetry.position", window=10)
>>> flash("build/robot_mc.bin") # CAN OTA 升级（进 bootloader → 擦/写/校验 → 跳回 App）
```

- shell 启动时被动发现配置 CAN 通道上的活动节点，并扫描匹配 VID/PID 的 CDC、
  vendor USB；运行中持续监测断连并发现新连接。连接信息包含 `mN`、固件
  `system.serial_number`（固定 16 位十六进制）、`can_id`（`config.can_id` /
  CAN 链路节点号）、固件版本 `fw_version_major.minor.revision.unreleased` 和
  硬件版本 `hw_version_major.minor.variant`。也可在 shell 中反复
  `connect(...)` 加入设备。
- 连接状态约每秒检查一次，连续两次探测失败才报告断开，以避免瞬时丢帧误判。
  CAN 自动发现依赖节点发送活动帧；静默节点可用 `connect(node_id=...)` 手动连接。
- `mN` 按本次 shell 会话中首次连接顺序分配；设备唯一性由
  `system.serial_number + can_id` 决定，CAN 再叠加总线（通道/速率），避免不同
  总线上的同号设备互相覆盖。CAN 上两个节点即使报告相同的 `system.serial_number`，
  只要 `can_id` 不同就会保持两个 `mN`；同一设备断开后重连仍复用原名称。
  若固件没有序列号端点或读取失败，会以连接路径作为临时身份并显示 `unknown`。
- 一台电机同时通过 CAN 和 USB 连接时，若 serial + can_id 相同（CAN ID 读不到时
  退回只看 UID）且只对应一台已连接设备，仍会合并为同一设备；serial 相同但
  `can_id` 不同则保留为独立的 `mN`。CAN 多节点共享同一个 CAN 通道/适配器，不会
  为每个节点重复打开 slcan 串口。shell 是串行访问，CAN 总线上仍必须只有一个
  主站发命令。
- 读：表达式（`m0.config.i_max`）；写：赋值（`m0.config.i_max = 3.5`，写后自动读回）；
  动作：`m0.action.xxx()`。
- **tab 补全**由 `__dir__` 提供，IPython 直接识别 `m0.config.`、`m1.action.` 等路径。
- 列出所有入口：`help()`。没有设备也能进 shell：先 `scan()` 诊断，再 `connect(...)`。

## 子命令

| 命令 | 说明 |
|---|---|
| `rmc` / `rmc shell` | 交互 shell（默认） |
| `rmc tree` | 设备自带的参数树（含类型/权限/单位/范围） |
| `rmc dump [--persist] [--json F]` | 读所有可读参数（`function` 端点会跳过——读=执行） |
| `rmc descriptor [--raw]` | 打印原始 JSON 描述符 |
| `rmc get NAME...` | 读参数 |
| `rmc set NAME VALUE [--no-verify]` | 写参数，打印读回值；被限幅时在 stderr 提示 |
| `rmc call NAME... [--read]` | 执行 `action.*`（`--read` 用 PARAM_READ 触发，ODrive 语义） |
| `rmc monitor NAME... [--rate HZ] [--count N]` | 周期读取 |
| `rmc scan [--seconds S]` | **只监听不发帧**，列出总线上的节点与消息（不会把设备打进 bus-off） |
| `rmc probe [--seconds S]` | 监听 + 读描述符的链路诊断 |
| `rmc backup FILE` | 把描述符里 `persist: true` 的参数导出 JSON |
| `rmc restore FILE [--yes] [--save]` | 回写（默认 dry-run 显示 diff；`--yes` 写；`--save` 再写 flash） |
| `rmc factory-reset --yes [--defaults] [--bootloader] [--protocol P] [--no-verify]` | 恢复出厂：默认**删除配置区**（擦两页并重启）；`--defaults` 改为写一份默认值；`--bootloader` 在 App 连不上时通过 OpenBootloader 擦两页；`P` = `cyberbeast`（默认）/`legacy`/`canopen` |
| `rmc erase-config --yes` / `rmc reset-config --yes` | 上面两种模式的显式别名 |
| `rmc liveplotter NAME... [--window S] [--rate HZ]` | 实时曲线（需 `robotmc[plot]`） |
| `rmc bench [--enable] [--profile hold\|sine\|step]` | 单关节实时台架：帧级控制 + 伺服环 + 时延统计（CYBERBEAST，见下） |
| `rmc motion csp\|csv\|torque\|current [--enable]` | 三种协议统一的 CSP/CSV/转矩/电流运动（见下） |
| `rmc flash FILE [--addr A] [--erase auto\|pages\|none] [--no-verify] [--no-enter] [--wait S]` | CAN OTA 升级：进 OpenBootloader → 擦/写/校验 → 跳回 App（见下） |
| `rmc recover [FILE] [--wait S]` | 变砖恢复：只按 bootloader 的 500 kbit/s 持续发 SYNC，抓到握手后（可选）刷机 |
| `rmc version` / `--version` | 版本 |

连接选项（可写在子命令前或后）：

```
--interface slcan|pcan|socketcan|gs_usb|kvaser|vector|...
--channel COM3 / PCAN_USBBUS1 / can0            （slcan/pcan/socketcan 不给时自动猜）
--bitrate 1000000   --fd --data-bitrate 5000000
--can-id 1          --master-id 0xFE            --timeout 1.0
--protocol cyberbeast|legacy|canopen            （设备当前 config.can_prot）
--port COM7（CDC）  --usb（vendor interface）    --vid/--pid/--usb-interface
--can（兼容 mc_ep.py 的写法，可省略）
```

`--protocol legacy|canopen` 只支持 Classic，不能与 `--fd`/`--port`/`--usb` 同用。

## 恢复出厂（删除配置区）

```bash
rmc factory-reset --yes              # 删除两页配置（0x0807C000/0x0807E000）+ 重启
rmc factory-reset --defaults --yes   # 只把默认值写进 flash，不擦配置页
rmc erase-config --yes               # 与第一条相同
rmc reset-config --yes               # 与第二条相同

# 设备当前不在 CYBERBEAST 时
rmc factory-reset --yes --protocol legacy  --can-id 3 --bitrate 1000000
rmc factory-reset --yes --protocol canopen --can-id 5 --bitrate 1000000
```

两种语义的区别：

| 命令 | 固件动作 | 重启后 |
|---|---|---|
| `erase-config` | `action.erase_config`：擦两页、回读校验、重启 | `system.prefs_loaded=false`、`prefs_sequence=0`，旧固件留下的未知记录也一起消失 |
| `reset-config` | `action.reset_config`：默认值写进 flash、重启 | `system.prefs_loaded=true`、`prefs_sequence` 递增，flash 上仍有一块有效配置 |

- 两者都会把 `CAN_ID/CAN_PROT/CAN_BAUD` 恢复成出厂值
  （**CYBERBEAST / Classic 1 Mbit/s / node 1**），标定/零点/齿槽表全部清空；
  重启后必须重新 `action.calibrate` + `action.save`。
- 命令回执后设备约 0.5 s 复位。默认会关闭链路、按出厂默认重连并核对
  `prefs_loaded` / `prefs_sequence`；`--no-verify` 跳过。用 `--port`（native CDC）
  连接时，恢复出厂会把 `usb_proto` 改回 1（SLCAN），CDC 不再响应 endpoint，
  命令只提示、不重连——用 `--usb` 或 CAN 复核。
- `--protocol legacy` / `--protocol canopen` 不需要 endpoint 描述符：rmc 直接发
  协议帧（LEGACY：先 `CONTROL=menu` 再 `CONTROL=5/4`；CANopen：先读 `0x6041`
  失能，再写 `0x2010:00="ERAS"` 或 `0x1011:01="load"`），随后仍按 CYBERBEAST 出厂
  默认重连核对。`--protocol` 是全局选项，LEGACY/CANopen 的
  `tree/get/set/monitor/motion` 也用它（见下一节）。
- 没有 `--yes` 只打印警告，连设备都不会打开。
- `action.erase_config` 是新增固件动作；老固件请用 `--defaults`，或升级后再擦。
- **App 连不上 / 设备停在 bootloader**：加 `--bootloader`（等价 `--no-enter`），
  工具不连 App，直接通过 OpenBootloader 只擦 `0x0807C000`/`0x0807E000` 两页配置
  并整页回读，然后跳回 App。`--wait S` 此时是等 SYNC 握手的秒数（默认进过 App
  不等，否则 15 s）；`--go-addr 0` 停在 bootloader。`rmc factory-reset --yes`
  在连不上 App 时也会自动走这条路径，所以配合 `rmc recover --wait 60` 就能在
  "没有任何 endpoint 通道"时恢复出厂。
- **只擦 `CONFIG_PAGES`**（页 62/63），绝不 mass erase、不碰 bootloader / App 区
  （`ota.erase_config_pages()` 是库入口）；bootloader 若拒绝配置页，回读校验会报
  "配置页没有被擦掉"并给出 J-Link 的擦除范围（**只擦这两页，不要整片擦**）。
- **socketcan 例外**：速率归内核管，App（1 Mbit/s）与 bootloader（500 kbit/s）
  不能一条命令切换，工具会直接拒绝并给出分两步的命令；`--bootloader` 下擦完也
  不会自动核对（无法把接口切回 1 Mbit/s），会打印手动核对命令。

shell 里同名入口：

```python
factory_reset(yes=True)               # 删除配置区
factory_reset(defaults=True, yes=True)  # 写默认值
erase_config(yes=True, enter=False, wait=60)  # App 连不上：bootloader 擦两页
```

## 三种 CAN 协议（LEGACY / CYBERBEAST / CANopen）

`--protocol` 选择**设备当前运行**的协议（对应 `config.can_prot` 0/1/2），不是切换
设备协议。切换设备协议仍走 CYBERBEAST endpoint 或 USB：

```bash
# 当前是 CYBERBEAST 时切到 CANopen（改完 save + reboot 生效）
rmc set config.can_prot 2
rmc set config.can_id 5
rmc call action.save
rmc call action.reboot

# 然后按 CANopen 访问
rmc --protocol canopen --can-id 5 --channel COM7 tree
rmc --protocol canopen --can-id 5 get config.vel_gain
rmc --protocol canopen --can-id 5 set config.vel_gain 20
rmc --protocol canopen --can-id 5 call action.save
```

```bash
# LEGACY（config.can_prot=0）
rmc --protocol legacy --can-id 3 --channel COM7 tree
rmc --protocol legacy --can-id 3 get telemetry.position
rmc --protocol legacy --can-id 3 set command.p_des 1.0
rmc --protocol legacy --can-id 3 call action.motor_mode
```

- **CYBERBEAST**：29-bit 扩展帧，支持 FD（`--fd`）；参数树来自固件 JSON 描述符。
- **LEGACY**：11-bit 标准帧，Classic、节点号 1..127。rmc 用
  `READ_VARS` 轮询出 `telemetry.*` 与只读 `config.*`，用 `SET_PV/SET_GAINS/
  SET_TFF` 写 `command.*`；`action.*` 对应 `CONTROL` 1..6。LEGACY 的
  `CAN_VAR_VERSION` 只有 `major + 0.01*minor`，没有 revision/unreleased，
  所以 shell 显示 `1.1.x` 而不是伪造 `1.1.0`；完整版本用 CYBERBEAST/CANopen。
  没有描述符，端点表是 rmc 内置的合成表（每次读一个/两个浮点，比 CYBERBEAST 慢）。
- **CANopen**：11-bit，Classic、节点号 1..127。`od.x<index>.<name>` 暴露整个
  对象字典；常用对象另有别名：`config.vel_gain` / `config.pos_gain` /
  `config.i_max` / `config.gr` / `telemetry.position` / `cia402.controlword` /
  `timing.total_max` … SDO 支持 expedited + segmented，`0x100A` 版本字符串
  会自动分段读。`action.save/reset_config/erase_config/reboot/clear_fault/
  nmt_start/nmt_stop` 直接写 OD/NMT。
- 三种协议的恢复出厂见上一节；LEGACY/CANopen 的 `action.save` 语义与
  CYBERBEAST 相同（写 flash，门极必须关闭）。

### 统一运动（CSP/CSV）

```bash
# 先试运行：只读检查，不使能、不发控制帧
rmc --protocol canopen --can-id 5 motion csp --position 0.5 --velocity 30 --current 4

# 真的动：CSP 到 0.5 转（输出轴），速度限幅 30 RPM，电流限幅 4 A（电机端）
rmc --protocol canopen --can-id 5 motion csp --position 0.5 --velocity 30 \
    --current 4 --duration 3 --rate 50 --enable --csv run.csv

# CSV：输出轴 60 RPM
rmc --protocol legacy --can-id 3 motion csv --velocity 60 --current 3 \
    --duration 3 --enable
```

- 单位：`--position` 输出轴**转**、`--velocity` 输出轴 **RPM**、`--torque`
  输出轴 **N·m**、`--current` **电机端 A**。固件内部按 `GR`/`KT` 换算，三种
  协议对用户是同一套单位。
- 不加 `--enable` 只打印计划和当前状态；退出/异常时自动回 MENU（关栅）或
  CiA 402 失能。
- CYBERBEAST 走 `CyberBeastMaster` 的 CSP/CSV/TORQUE/CURRENT 帧；LEGACY 走
  固件新增的 `0x7/0x8/0x9/0xA`（**所有多字节量小端**，rmc 自动按小端打包）；
  CANopen 走 RPDO1/2/3 + SYNC，状态从 TPDO1/2 取。
- CANopen 的 `--current` 默认读 `config.i_max`（OD `0x2000:09`），按
  `0x6073` 千分比下发；`0x607F` 只用于 CSP 的速度限幅。
- `--csv` 写 `t,position_rad,velocity_rad_s,current_a`；CANopen 的电流列由
  TPDO2 的转矩按 `KT·GR` 估算，LEGACY 的遥测帧只有位置/速度，所以电流列留空
  （NaN）。

## Python 库

```python
from rmc import connect

with connect(interface="slcan", channel="COM3") as dev:
    print(dev.info())                    # 传输/固件/描述符 CRC
    print(dev.config.i_max)              # 属性读（每次访问都走总线）
    dev.config.i_max = 3.5               # 属性写（写后读回）
    dev.action.save()                    # 动作
    print(dev["telemetry.position"])     # 等价字典访问
    print(dev.read("telemetry.i_q"))
    dev.write("config.i_max", 4.0)

    backup = dev.backup()                # persist 参数 dict
    dev.restore(backup, dry_run=False)   # 回写，返回逐条结果

# 恢复出厂是独立动作：会关闭链路、等待重启并按出厂默认重连核对
# from rmc import factory_reset
# factory_reset(dev, mode="erase")     # 或 mode="defaults"

# 其它协议：同一套 Device 接口，只是 link 不同
with connect(protocol="legacy", interface="slcan", channel="COM7", node_id=3) as dev:
    print(dev.telemetry.position)
    dev.command.p_des = 1.0

with connect(protocol="canopen", interface="slcan", channel="COM7", node_id=5) as dev:
    print(dev.config.vel_gain, dev.cia402.statusword)
    dev.action.save()

# 统一运动（不加 enable 只做只读检查）
from rmc import motion
motion.run(dev, "csp", position=0.5, velocity=30.0, current=4.0,
           duration=3.0, rate=50.0, enable=True)
```

- 代理树只构造不读总线；只有取值/显示时才读。**动作端点的 `repr` 不会执行它**。
- 写操作：客户端先拒绝 NaN/Inf；真实范围由固件在 `endpoint_handler()` 里限幅，
  可读端点写后自动读回，因此 `set` 能看出“被限幅/被拒绝”。
- `command.*`（`t_ff/p_des/...`）写入即刷新固件命令租约（与 CAN 帧语义一致）。

## 实时层与台架（`rmc.realtime` / `rmc bench`）

SDO（`dev.read/write`）是"一问一答"，一次往返一帧，适合配置；**闭环不要用它**。
控制帧在固件里是 40 kHz 中断直接处理的，而且每条单播指令都回一条 8 字节状态
（位置/速度/电流/错误/模式/两路温度），所以 N 轴一拍只要 2N 帧：

```python
from rmc import CyberBeastMaster, ServoLoop, MitRanges, open_bus

bus = open_bus("slcan", "COM7", 1_000_000)
master = CyberBeastMaster(bus, master_id=0xFE).start()
ranges = MitRanges(pos_max=12.5, vel_max=65, kp_max=500, kd_max=5, tau_max=5,
                   cur_max=12 * 9)          # cur_max = i_max × gr
master.set_ranges(ranges)                   # 多轴时 set_ranges(ranges, node=2)

loop = ServoLoop(master, {"joint1": 1}, rate=100.0, mode="csp",
                 i_max=12.0, ranges=ranges, vel_limit=2.0)
# 播种要用**实测位置**：master.position() 在第一帧控制反馈回来之前是 NaN。
# 单轴场景最省事的是先用 Device 读一次 telemetry.position（见上文 Device 示例）。
loop.seed("joint1", 0.0)
loop.set_target("joint1", 0.2)              # 非阻塞；线程按 100 Hz 插值下发
loop.start()
...
print(master.state(1))                      # 缓存，零总线等待
loop.stop(); master.stop()
```

- `ServoLoop` 不管主线程卡多久都继续按最后一拍目标下发（等于 keepalive），
  所以固件的 `config.can_timeout` 不会在策略推理 200 ms 时卸力。
- 目标之间按 `vel_limit` 线性插值；要梯形加减速就把 `config.input_mode` 设 5，
  要加加速度受限的 S 曲线就设 10（配合 `config.trap_jerk_limit`）。
- MIT 帧是 12 位定标（kp 分辨率 0.12 N·m/rad），纯位置场景用 CSP 更干净；
  CSP 帧的 `amps` 是**电机端电流限幅**，0 会被固件当真（等于没力矩），
  所以 `ServoLoop(i_max=...)` 必须给真实值。
- 一个读线程、一条总线：控制/心跳进缓存，SDO 走 `master.bus_view` 给 `CanLink`。
  多轴用 `master.view_for(node)`（每节点一条队列），否则两个节点的 SDO 应答会
  互相吃掉。
- CAN FD：`ServoLoop(..., fd=True)` 会发 12 字节 CSP 帧（固件 FD 路径只认 12 字节，
  8 字节会被静默丢掉）；MIT 帧在 FD 下仍是 8 字节。台架对应 `rmc bench --fd`，
  前提是驱动器 `config.can_baud > 1M` 且总线上电后按 FD 跑（`system.can_fd`）。

台架一条命令（Windows + CANable COM7）：

```bash
rmc bench --channel COM7                          # 只读检查：身份/限位/当前状态
rmc bench --channel COM7 --enable --profile sine --amplitude 0.1 --duration 10
rmc bench --channel COM7 --enable --input-mode 5 --can-timeout 300 --save
```

`--enable` 才使能电机；退出时自动回 `MENU_MODE`（关栅）。输出里有伺服频率、
最大帧间隔、总帧数/丢弃数/异常数、跟踪误差，可直接对照 LeRobot 30 Hz 的验收指标。
`--save` 会把当前配置写 flash（`system.save_status=1` 表示成功；门极必须关闭）。
运行中如果 0.5 s 收不到反馈、或驱动器上报错误，会自动停止下发而不是继续盲发。

## 固件升级（CAN OTA，`rmc flash`）

固件分两段：`0x08000000` 起 32 KB 是 **OpenBootloader**，App 在 `0x08008000`。
`rmc flash` 把 `tools/blcan.py` 的整套流程收进一条命令：让设备停在 bootloader
（`action.enter_bootloader_mode`）→ 握手 → 按镜像擦页 → 分块写 → 回读校验 →
跳回 App → 重新连上核对版本/配置。

```bash
# 一条命令升级（App 在跑时用这个，自动进 bootloader）
rmc --channel COM7 flash build/robot_mc.bin

# 已经在 bootloader 里（上次升级中断、或从串口菜单 'b' / blcan.py 进来的）
rmc --channel COM7 flash build/robot_mc.bin --no-enter

# Keil 产物自带地址，不用 --addr
rmc --channel COM7 flash Keil/Objects/robot_mc.hex

# 变砖恢复（App 起不来、连不上、或上次升级半途失败）：
# 持续发 SYNC，等 bootloader 每次复位后 200 ms 的握手窗口，抓到就直接刷
rmc --channel COM7 recover build/robot_mc.bin --wait 60
```

| 选项 | 说明 |
|---|---|
| `--addr A` | `.bin` 的加载地址，默认 `0x08008000`（`.hex` 自带地址） |
| `--erase auto\|pages\|none` | `auto`（默认）只擦镜像覆盖的页；**没有**整片擦选项（会连 bootloader + 配置页一起没） |
| `--pages 4,5` | `--erase pages` 时的页号 |
| `--chunk-size N` | 写入块 1..256 字节，默认 256 |
| `--no-verify` | 跳过逐块回读（默认校验，不建议关） |
| `--go-addr A` | 升级后跳转地址，默认 `0x08008000`；`0` = 停在 bootloader |
| `--no-enter` | 不连 App、不发 `enter_bootloader_mode` |
| `--wait S` | 等 bootloader 握手的秒数。默认：进过 App 时 slcan 5 s（USB-CDC 重新枚举）、其他接口不等；连不上 App / `--no-enter` 时自动等 15 s（`0` = 不等/只试一次） |
| `--erase-timeout S` | 擦除 ACK 超时，默认 120 s |
| `--no-check` | 跳转后不重新连 App 核对 |

- bootloader **固定 500 kbit/s、Classic、11-bit 帧**，与 `config.can_baud` 无关；
  `--bitrate/--fd/--data-bitrate` 只用于升级前连 App。工具会先关掉 App 速率的总线
  再开 500 kbit/s（两个速率同时在线上会把 FDCAN 打进 bus-off），升级完才重新连 App。
- **后端**：和其它命令一样支持 python-can 的全部后端（`--interface slcan|pcan|
  socketcan|gs_usb|kvaser|vector|…`），500 kbit/s 由工具在后端构造时设置。
  **socketcan 例外**——它的速率归内核管（python-can 只收发），需要先
  `sudo ip link set can0 down && sudo ip link set can0 up type can bitrate 500000`；
  App（默认 1 Mbit/s）与 bootloader 速率不同时一条命令切不过去，工具会直接提示分两步：
  `rmc … call action.enter_bootloader_mode` → 改 `ip link` → `rmc … flash … --no-enter`。
- **USB-CDC SLCAN 直连**（N32 OpenBootloader 的 0.6.0 新固件）：bootloader 自己枚举
  CDC-SLCAN，沿用 App 的 VID/PID/UID 序列号，Windows 上通常还是同一个 COM 口；App
  复位后 `rmc` 等它重新枚举再 SYNC（`flash`/`erase-config` 进 bootloader 后默认
  最多等 5 s，可用 `--wait` 改；`--wait 0` 只试一次）。不接 CANable 也能
  `rmc flash` / `recover` / `erase-config --bootloader`；`recover --interface slcan`
  还允许 COM 口尚未出现（上电后才枚举）。bootloader 的 SLCAN 只支持 `S6`
  (500 kbit/s) 和 11-bit 标准帧。旧 bootloader 仍必须用独立适配器。
- 镜像必须落在 `0x08008000..0x0807BFFF`，超出范围直接拒绝（bootloader 或配置页
  擦掉就只能用 J-Link 重烧）；`--erase pages` 的手工页表同样只接受 App 区页。
- `.hex` **保留文件里的段地址**（有空洞也不会压平）；只有在显式给 `--addr` 时才
  会把它合并成从该地址开始的连续镜像。`.bin` 默认 `0x08008000`。
- 刚进 bootloader 后**第一个 erase 常 ACK 超时**（bootloader 掉出升级模式），工具会
  自动重新 SYNC 再擦一次；写入/回读校验遇到丢帧（例如
  `等待 CAN 帧超时（期望 ID 0x000, 0x011）`）也会**重新握手并重试当前块**，不会
  直接把整次升级判死。
- N32 OpenBootloader 在协议检测完成后再收到 SYNC（ID `0x128` + `0x7F`）会当成
  未知命令回 NACK；`rmc` 把这种 NACK 视为“bootloader 已在命令模式，继续”，所以
  `flash`/`recover`/`erase-config --bootloader` 的“先等 SYNC 再升级”不会因此失败
  （0.5.2 修复）。
- `rmc flash` 如果**连不上 App**（典型状态：上次升级失败后设备停在 bootloader，
  或已从坏镜像启动），会自动改按 bootloader 继续；失败时打印 `rmc recover` 提示。
- **变砖恢复**（App 起不来、连不上，工具一直报 SYNC 超时）：`rmc recover <固件>`
  ——它不连 App，只按 500 kbit/s 持续发 SYNC，每 2 s 提示一次；这时给板子上电/
  按复位，抓到 bootloader 复位后 200 ms 的握手窗口就直接刷。不给固件则只把设备
  停在 bootloader 里。**只要 bootloader 还在（OTA 永远不碰它），就不需要 J-Link。**
- 返回码：`0` 成功；`1` 写入完成但升级后自检失败（连不上 App 或
  `prefs_loaded=false`）；`2` 失败（未写入 / 校验失败）。
- 升级**只擦 app 区**，参数/零点/标定 LUT 都保留。升级后核对
  `system.prefs_sequence`（应与升级前相同；描述符增删参数时首启会重写一次）。

交互 shell 里同样可用（会先停掉后台发现、断开设备、关掉共享总线，升级完自动恢复）：

```python
>>> flash("build/robot_mc.bin")            # App 在跑：自动进 bootloader
>>> flash("build/robot_mc.bin", enter=False, wait=60)   # 已在 bootloader / 变砖恢复
```

Python 库：

```python
from rmc import ota

ota.upgrade("build/robot_mc.bin", interface="slcan", channel="COM7")  # 需已在 bootloader
ota.erase_config_pages(bus)                                          # 只擦两页配置
# 或者先让设备进 bootloader：
from rmc import connect
dev = connect(interface="slcan", channel="COM7")
ota.enter_bootloader(dev)
dev.close()
```

## 排障

- **启动时看到 CDC/vendor 发现失败**：已经连上一台设备后，CDC 超时/端口占用和
  未装 WinUSB 的 vendor 二次发现失败通常是噪声，默认不再逐条打印；`rmc -v` 可看
  完整错误。显式 `--interface/--channel` 时不会再扫 USB，作为 CAN 通道打开的串口
  也不会被当 CDC 重复打开。
- **`rmc --usb` 报“找不到 USB 设备 1209:4342”**：装的是 PyPI 上的旧版 `robotmc
  0.2.0`。1.1.0 固件的 VID/PID 已经是 `0x16D0:0x117E`；升级到 0.3.1 及以上：
  `pip install -U robotmc`（或仓库内 `pip install -e tools/rmc`）。MI_02 用 Zadig
  绑定 WinUSB/libusb 后即可 `rmc --usb`。
- **外部 SLCAN（canable2-fw）能发不能收 / 时好时坏**：确认 `config.can_baud`
  与 `--bitrate` 一致；如果之前把适配器关掉过，控制器可能已经到 error-passive
  （`telemetry.can_tec` ≈128）甚至 bus-off（≈248），用 `rmc --usb call
  action.reboot` 重启后再试。测试期间尽量让适配器保持打开（它会 ACK 心跳）。
- **电机精灵等 GUI 在集成 SLCAN（COM12）打不开、`O` 被 BEL**：它们通常固定发
  `Y2/Y5`；1.1.0 起 Classic 下忽略 `Y`，且 `C` 会清空上一次的 `S/Y` 请求。
  更新固件后重新打开即可。
- **写参数报 "endpoint N 写没有应答"**：2026-12-12 台架复盘——**旧固件**
  （2026-12-12 之前的镜像）的 PARAM_WRITE 应答帧本身是坏的（ID 的 `src` 变成 88、
  载荷多一个字节），主站收不到匹配的 ACK，但**写入其实生效**。刷成当前分支固件后
  ACK 恢复正确（`0x1087F804 1->254 [00 00 b6 00 00 00 00 00]`）。工具现在只等
  0.4 s ACK（确认过不回 ACK 后降到 0.06 s），然后**以读回值为准**、只提示一次，
  所以新旧固件都能用；`--no-verify` 之类只发不读的场景仍然会报这个错。
  诊断：`node tools/rmc/web/tests/write_probe.mjs COMx config.input_mode 3`。
- **一帧都没有**：先 `rmc probe`（只监听）。检查 CANH/CANL、120 Ω 终端、
  速率是否等于 `config.can_baud`、`config.can_prot` 是否和 `--protocol` 一致
  （0=LEGACY / 1=CYBERBEAST / 2=CANopen）。LEGACY 没有广播帧，`scan` 会主动探
  配置的 `--can-id`；CANopen 看 `0x700+node` 心跳，静默节点用 `--can-id` 直接
  连（rmc 会 SDO 探 `0x1000`）。
- **CANopen `set` 读回没变**：`0x6040` 写控制字后状态按 CiA 402 跳转；`0x6060`
  在使能期间改模式会走重播种。先用 `rmc --protocol canopen get cia402.statusword`
  确认状态，再写目标；`0x1010` 只写 `:01`（`:00` 是条目数）。
- **用错波特率之后再也连不上**：设备 TX 队列卡在一帧等 ACK，`can_tec` 会到 ~248
  且不会自愈。用 USB 读 `telemetry.can_tec`（>128 即中招）后
  `rmc --port COMx call action.reboot`。
- **刷了固件后报 “接口版本不匹配”**：CDC/USB 会返回 `EP_ERR_VERSION`，`rmc`
  会自动重下描述符；自定义长连接必须重连。
- **5M FD 不通**：确认 `config.can_tdc = -1`（自动）并重启（TDC 只能 init 时写）。
- **同一总线只能有一个主站**：固件从收到的帧里学习 master id，两个上位机同时发
  命令会把应答抢走。

## 与 `tools/mc_ep.py` 的关系

`rmc` 覆盖了 `mc_ep.py` 的全部功能（同样的参数名、同样的 CAN/USB 传输），
并且命令行写法兼容：`python tools/mc_ep.py --can tree` → `rmc --can tree`。
仓库里的 `tools/mc_ep.py` 现在是**转发到 rmc 的弃用 shim**（打印 warning），
老脚本不用改。

## 本地测试（不接硬件）

三层，按需要选：

### 1) 单元测试（python-can virtual 总线，同进程假设备）

```bash
cd tools/rmc
pip install pytest python-can
python -m pytest -q            # 或：仓库根 make hosttest-rmc
```

覆盖：描述符流/CRC、Classic 分段读写、FD 64 字节分片、写后读回、动作端点、
属性树、tab 补全（rlcompleter + IPython）、backup/restore、CLI 接线，以及
`rmc flash` 的 OTA 流程（`tests/test_ota.py`：假 OpenBootloader 的擦页/写入/
回读/跳转、"第一个 erase 超时就重新 SYNC"、镜像范围拒绝、11-bit slcan 帧）。
新增 `tests/test_legacy_transport.py` / `test_canopen_transport.py`：LEGACY
合成参数树与 CSP/CSV 帧、CANopen 全量 OD 表 + segmented SDO + RPDO/SYNC +
CiA 402 使能/失能。

### 2) 跨进程端到端（推荐：测 CLI / shell / mc_ep shim）

`virtual` 总线只在进程内可见，所以这里用 python-can 的 **udp_multicast**
（需要 `pip install msgpack`）：

```bash
pip install python-can msgpack

# 终端 1：模拟设备（node=1，参数表见 tests/fake_device.py；Ctrl-C 退出）
python tools/rmc/tests/sim_device.py

# 终端 2（注意：未安装时要在 tools/rmc 目录下执行 python -m rmc）
cd tools/rmc
C="--interface udp_multicast --channel 239.74.163.10:28700"   # bash
python -m rmc $C tree
python -m rmc $C get config.f
python -m rmc $C set config.f 2.5
python -m rmc $C set config.f 99        # 设备限幅 -> 读回 5，stderr 提示
python -m rmc $C call action.save
python -m rmc $C monitor config.f config.i8 --count 5 --rate 20
python -m rmc $C backup /tmp/cfg.json
python -m rmc $C restore /tmp/cfg.json              # dry-run
python -m rmc $C restore /tmp/cfg.json --yes
python -m rmc $C                                    # 交互 shell，m0.<TAB>
```

Windows PowerShell 里把 `$C` 换成数组：`$C = @("--interface","udp_multicast",
"--channel","239.74.163.10:28700")`，调用写 `python -m rmc @C tree`。

shell 里可以验证补全与代理：

```python
m0.config.f            # 读
m0.config.f = 1.5      # 写
m0.action.save()
watch("m0.config.f", count=3, rate=2)
backup()                # 返回 dict
help()
```

验证旧入口（仓库根执行）：

```bash
python tools/mc_ep.py --can --interface udp_multicast \
       --channel 239.74.163.10:28700 tree
```

### 3) 装成 wheel 再测（最接近用户）

```bash
python -m build
python -m venv .venv-rmc
.venv-rmc\Scripts\activate            # Linux: source .venv-rmc/bin/activate
pip install dist/robotmc-0.6.0-py3-none-any.whl   # 版本号按 dist/ 里的实际文件
rmc --version
```

（改代码时用 `pip install -e .` 更方便，`rmc` 命令会立刻反映改动。）

### 4) 连真机

先 `rmc scan`（**只听不发帧**，不会把设备打进 bus-off），再 `rmc tree` /
`get` / `set` / `call` / `monitor`；shell 里试 `m0.<TAB>`。
CANable 不给 `--channel` 时会自动按 VID:PID 找串口。

## 发布

```bash
cd tools/rmc
rm -rf dist                      # Windows: Remove-Item -Recurse -Force dist
                                 # 旧版本留在 dist/ 里会让下面的 dist/* 一起上传并失败
python -m build --no-isolation   # 生成 dist/；没有网络/构建隔离卡住时用 --no-isolation
python -m twine check dist/*
python -m twine upload --repository testpypi dist/*   # 可选：先发 TestPyPI
python -m twine upload dist/*
```

上传凭据用 API token（不要用账号密码）：在 PyPI → Account settings → API tokens
建一个只限 `robotmc` 项目的 token，然后

```bash
set TWINE_USERNAME=__token__
set TWINE_PASSWORD=pypi-xxxx        # Linux/macOS: export ...
python -m twine upload dist/*
```

同版本号不能覆盖上传；改完必须把 `rmc/version.py` 加一版重新 build。

协议细节见 `Core/Inc/endpoint.h`、`Core/Src/can_cyberbeast.c` 与仓库
`docs/DEV.md` 的 “endpoint 协议 / CAN：协议选择与 CYBERBEAST” 两节。
