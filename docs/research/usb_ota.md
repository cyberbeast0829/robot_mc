# USB 固件升级（USB OTA）调研：bootloader CDC-SLCAN 虚拟 CAN

> 状态：已按本方案实施（2026-12-22），**待上板验证**（实现文件与构建结果见文末
> 「实施记录」）。前面的方案分析与测试清单仍是实施依据。
> CAN OTA 的既有契约仍以 [DEV.md](../DEV.md) 的「Flash 布局与 OTA 契约」为准。
>
> 调查对象：本仓库（App）和兄弟仓库 `D:\projects\cheetah\OpenBootloader`（下称 OpenBootloader）。
>
> 修订说明：上一版建议「把 App 的 vendor interface 2 搬进 bootloader、rmc 增加
> `rmc --usb flash` 新协议」，**已废弃**。本版按用户要求：不移植 vendor interface 2，
> bootloader 只枚举 USB CDC，主机仍说 CAN 升级协议，只是这些 CAN 帧经 USB CDC 的
> SLCAN（虚拟 CAN 适配器）进出 bootloader。

## 一句话结论

Bootloader 只枚举一个 **USB CDC ACM 虚拟串口**，在 CDC 上跑 App 已经在用的
**SLCAN（LAWICEL / CANable 2.0 兼容）字符协议**；把主机经 SLCAN 发来的 8 字节 CAN 帧
直接喂给现有 OpenBootloader 的 CAN 命令状态机（一个「虚拟 FDCAN 帧源」），应答再编码成
SLCAN 帧回主机。主机侧仍用现有 CAN OTA 流程（例如默认的
`rmc --interface slcan --channel COMx flash firmware.bin`）和现有 CAN bootloader 协议
（CAN ID=命令码、`SYNC=0x7F`、`ACK=0x79` 等），**`rmc.ota` 的擦/写/校验/跳转逻辑不需要
改协议**；不需要 vendor interface 2，不需要 WinUSB/Zadig，也不需要给 `rmc` 写 USB
bootloader 客户端。物理 CAN（外部 CANable/PCAN）路径可原样保留。

## 1. 现状（读代码确认）

### 1.1 App 的 CDC 现在就是 SLCAN CAN 适配器

| 事实 | 位置 |
|---|---|
| `config.usb_proto` 默认 SLCAN：CDC 上跑 CANable 2.0 兼容的 SLCAN 命令集；native 模式才是 ASCII 菜单 + `0xAA` 帧 | [DEV.md](../DEV.md#L937-L945)、[DEV.md](../DEV.md#L953-L965) |
| SLCAN 编解码纯逻辑（不依赖 USB/FDCAN）在 `slcan_codec.c/.h`：`slcan_decode`/`slcan_encode`，支持 `t/T/r/R/d/D/b/B` 帧和 `O/C/L/S/Y/M/A/V/E` 命令 | [slcan_codec.h](../../Core/Inc/slcan_codec.h)、[slcan_codec.c](../../Core/Src/slcan_codec.c) |
| App 的 `slcan.c` 是 CDC↔FDCAN 总线桥：主机→本节点单播只本地投递（`inject_ring`）不上总线，广播/其他节点上总线，控制器 TX 可回显；USB RX 字节进环形缓冲，主循环 `slcan_poll()` 解析命令并给 CDC IN 发包 | [slcan.c](../../Core/Src/slcan.c#L471-L532)、[slcan.c](../../Core/Src/slcan.c#L637-L702) |
| CDC 数据端点：EP1 IN（device→host）、EP3 OUT（host→device），都是 bulk 64 B；EP2 IN 是 CDC 通知端点（不用） | [usb_desc.c](../../Core/Src/usb_desc.c#L136-L170)、[usb_conf.h](../../Core/Inc/usb_conf.h#L60-L76) |
| App 用 EP1 IN 完成中断置 `packet_sent`，一次只挂一个发送包；USB 中断只做拷贝/标志，解析在主循环 | [usb_endp.c](../../Core/Src/usb_endp.c#L60-L100)、[usb.c](../../Core/Src/usb.c#L139-L154) |
| App 的 `MX_USB_Init()` 配 48 MHz USB 时钟、PA11/PA12 AF10、USB_FS_LP/WKUP 中断、EXTI18，先 `Virtual_Com_Port_BuildSerial()`（芯片 UID）再 `USB_Init()` | [usb.c](../../Core/Src/usb.c#L57-L103) |
| `action.enter_bootloader_mode` 与传输无关：只要求门极关闭、置 pending；FSM 先回完应答，随后写 magic `0xB00710AD` 到 `0x20023FF0` 并软复位 | [endpoint_defs.c](../../Core/Src/endpoint_defs.c#L2511-L2514)、[fsm.c](../../Core/Src/fsm.c#L966-L1007) |

### 1.2 主机侧 `rmc` 已经支持「SLCAN 当 CAN 接口」

| 事实 | 位置 |
|---|---|
| `rmc` 默认 CAN 接口就是 `slcan`；`SlcanBus` 直接开 COM 口并按 CANable 命令集通信 | [protocol.py](../../tools/rmc/rmc/protocol.py)（`DEFAULT_CAN_INTERFACE = "slcan"`）、[can.py](../../tools/rmc/rmc/transport/can.py#L83-L219) |
| `SlcanBus` 初始化发 `C` → `S<码>`（500 kbit/s 对应 `S6`）→（可选 `Y`）→ `M0` → `A1` → `O`；串口读到的行以 `\r` 分隔，标准帧是 `t<3位ID><1位长度><数据>`，遇到 `BEL` 认为命令被拒 | [can.py](../../tools/rmc/rmc/transport/can.py#L107-L134)、[can.py](../../tools/rmc/rmc/transport/can.py#L141-L191) |
| `rmc` 走 bootloader 时 `open_bootloader_bus()` 用固定 500 kbit/s、Classic；对 `slcan` 就是 `SlcanBus(channel, 500000, False, ..., tty_baudrate)` | [ota.py](../../tools/rmc/rmc/ota.py#L390-L411) |
| `Bootloader` 类的 CAN 协议帧用 `extended=False`（标准 11 位帧）；命令码放 CAN ID，数据 8 字节；擦/写/校验/GO 全在这层 | [ota.py](../../tools/rmc/rmc/ota.py#L231-L388)、`OpenBootloader/CAN_Bootloader_Protocol.md` |
| `cmd_flash` 拒绝的是 `--port`/`--usb`（App 的 CDC endpoint 帧 / vendor USB 帧），**`--interface slcan` 是正常 CAN 路径，不拒绝** | [cli.py](../../tools/rmc/rmc/cli.py#L1056-L1059) |
| 进入 bootloader 后 `cmd_flash` 会关掉 App 的 SlcanBus、睡 `RESET_SETTLE=0.8 s`、再用同一个 `interface/channel` 重新开 SlcanBus；`_post_flash_check` 也有 6 s 重连循环 | [ota.py](../../tools/rmc/rmc/ota.py#L61)、[cli.py](../../tools/rmc/rmc/cli.py#L1056-L1117)、[cli.py](../../tools/rmc/rmc/cli.py#L932-L971) |
| 参考：`guess_can_channel("slcan")` 按 USB VID:PID `16d0:117e` 或 "canable" 找 COM 口 | [can.py](../../tools/rmc/rmc/transport/can.py#L56-L80) |

> 注：所以目标用户体验可以就是现有的 `rmc flash`（默认 slcan）——只要 App 的 CDC 是
> SLCAN（出厂默认 `config.usb_proto=1`），进入 bootloader 后同一 COM 口还能响应 SLCAN。

### 1.3 OpenBootloader 侧

文件位置均在 `D:\projects\cheetah\OpenBootloader`：

| 事实 | 位置 |
|---|---|
| 只注册了 FDCAN + IWDG；USART 代码编进工程但注册被注释；工程里没有 USB 驱动/设备栈（`Drivers/` 只有 CMSIS + std_periph） | `OpenBootloader/App/app_openbootloader.c` L86-L117 |
| 上电查 `0x20023FF0` 的 magic；等于 `0xB00710AD` 则清成 42、`force_bootloader=1` 永久停；否则 200 ms 无接口检测就跳 `0x08008000`；主循环喂 IWDG | `Core/Src/main.c` L72-L110 |
| FDCAN 协议：命令码 = 11 位 CAN ID，参数在 8 字节 Data；`SYNC/ACK/NACK` = `0x7F/0x79/0x1F` | `CAN_Bootloader_Protocol.md`、`Core/Src/../openbl_core.h` |
| CAN 命令逻辑（`openbl_fdcan_cmd.c`）只通过 `OPENBL_FDCAN_SendByte/SendBytes/ReadByte/ReadBytes` 收发，且 `OPENBL_FDCAN_GetCommandOpcode()` 死等下一帧；内部读 FIFO 用 `FDCAN_GetRxFifoFillLevel/GetRxMsg`，发用 `FDCAN_AddMsgToTxFifoQ` | `Middlewares/N32/OpenBootloader/Modules/FDCAN/openbl_fdcan_cmd.c`；`OpenBootloader/Target/fdcan_interface.c` L210-L331 |
| `OPENBL_ProtocolDetection()` 的 `interface_detected` 首次检测后静态锁存；之后只调该接口的 `OPENBL_CommandProcess()` | `OpenBootloader/App/app_openbootloader.c` L134-L148；`Middlewares/N32/OpenBootloader/Core/openbl_core.c` L97-L117 |
| 内存/擦写/跳转与传输无关：`OPENBL_MEM_*` → `FLASH_Descriptor`/`RAM_Descriptor`；Flash 8 B double-word 写、8 KB 页擦 | `Middlewares/N32/OpenBootloader/Modules/Mem/openbl_mem.c`、`OpenBootloader/Target/flash_interface.c` |
| `OPENBL_FLASH_JumpToAddress()` 只做 `OpenBootloader_DeInit()`→`System_DeInit()`（`RCC_DeInit()`+停 SysTick）后跳转，**不关 USB 外设/中断** | `OpenBootloader/Target/flash_interface.c` L143-L159、`Core/Src/main.c` L127-L131 |
| Keil 工程（ARMCC 5.06u7，uC99=1）当前构建 Code=10068 + RO=600 + RW=268、ZI=9100；32 KB 分区由 scatter 强制 | `MDK-ARM/OpenBootloader.uvprojx`、`MDK-ARM/N32H473/LION_H473_Bootloader.build_log.htm`、`MDK-ARM/LION_H473_Bootloader.sct` |

硬件提醒：出货板没有 USB 座（[USER.md](../USER.md#L8-L10)），USB 升级只在带 USB 的
开发/台架板上可用。

## 2. 推荐方案：CDC-SLCAN 虚拟 CAN

```
PC: rmc（现有 CAN OTA：rmc.ota.Bootloader，走 slcan 通道）
     │   pyserial: SLCAN ASCII  (C / S6 / M0 / A1 / O, t... 帧)
     ▼
Bootloader USB CDC ACM（仅 CDC：interface 0 comm + interface 1 data）
     │  usb_slcan.c：字节环 → 行解析(slcan_codec) → 命令应答 + 帧编解码
     ▼  「虚拟 CAN 总线」：8 字节 CAN 帧的收/发队列（无物理 FDCAN 收发）
现有 OpenBootloader CAN 协议状态机（openbl_fdcan_cmd.c 原样）
     │   OPENBL_MEM_* / FLASH_Descriptor
     ▼
flash_interface.c：擦页 / double-word 写 / 读回 / Go → 跳 App
```

关键点：**虚拟 CAN 总线是「点对点」的**，SLCAN 主机发来的每一帧都直接投给 bootloader
自己的 CAN 协议处理器（不经过 FDCAN2 外设，也不需要 CAN 总线 ACK）；响应帧再编码成
SLCAN `t...` 回主机。主机看到的行为与一根只挂 bootloader 一个节点的 CAN 总线、或与
bootloader 自己的 CAN 协议完全一致。

### 2.1 Bootloader 的 USB：只保留 CDC

从本仓库复制 N32 的 `Drivers/n32h47x_48x_usbfsd_driver/**`（6 个 .c + 9 个 .h）到
bootloader，并复制/改造 App 的 USB 设备层：

| 来源（本仓库） | 在 bootloader 里的处理 |
|---|---|
| `Drivers/n32h47x_48x_usbfsd_driver/**` | 原样复制；Keil 加 include 路径和源文件组（App 的 Keil/GCC 都编过；bootloader 是 ARMCC5，uC99=1，第一次要编译冒烟） |
| `Core/Src/usb.c` | 保留 `MX_USB_Init()` 的时钟/引脚/中断/EXTI18/`BuildSerial`/`USB_Init`（[L57-L103](../../Core/Src/usb.c#L57-L103)）；`USB_Send_DATA` 改成整包 64 B（现有实现会截到 63 B） |
| `Core/Inc/usb_conf.h` | 保留 4 个端点号和 PMA 布局；只给实际用的 EP 回调命名（EP1 IN 完成 = CDC 发送完成，EP3 OUT = CDC 接收；EP1 OUT/EP3 IN 这些 vendor 方向的端点不初始化、不 arm） |
| `Core/Src/usb_desc.c/.h` | **只复制 App 描述符里的 CDC 部分**：IAD（CDC function，interface 0..1）+ interface 0 通信类（EP2 IN 中断）+ interface 1 数据类（EP3 OUT、EP1 IN）；**删掉 vendor interface 2 的 IAD/接口/端点**。VID/PID 保持 `0x16D0/0x117E`、iSerial 仍由芯片 UID 在 `BuildSerial()` 生成、bcdDevice 可改版本；bDeviceClass 仍是 `0xEF/0x02/0x01`（一个 IAD 的复合设备） |
| `Core/Src/usb_prop.c` | 复制后去掉 `slcan.h`/`endpoint_usb.h`/`slcan_reset()`/`endpoint_usb_reset()`/`myprintf` 等 App 依赖；保留标准请求和 CDC class 请求（GET/SET_LINE_CODING、SET_CONTROL_LINE_STATE 等，Windows usbser 枚举要用） |
| `Core/Src/usb_endp.c` | 不复用 App 的 endpoint_usb 邮箱：EP3 OUT 回调把收到的字节 `slcan_usb_rx_byte()` 进环并重新 arm；EP1 IN 回调 NAK 并置 `packet_sent = true`（照搬 App 的 CDC 发送完成模式） |
| `Core/Src/usb_istr.c`、`usb_pwr.c` | 基本原样（`usb_istr.c` 的 `pEpInt_IN/OUT` 回调表经 `usb_conf.h` 宏绑定） |
| IRQ | `Core/Src/n32h47x_48x_it.c` 加 `USB_FS_LP_IRQHandler` → `USB_Istr()`、`USB_FS_WKUP_IRQHandler` → `EXTI_ClrITPendBit(EXTI_LINE18)`（照 [App 的 it.c L308-L319](../../Core/Src/n32h47x_48x_it.c#L308-L319)）；`MX_USB_Init` 使能 NVIC，bootloader 设置优先级组/优先级 |

**为什么保留 IAD + interface 0/1 的复合形状，而不是改成单功能 `bDeviceClass=0x02`**：
Windows 上 usbser 的 COM 口号和驱动绑定挂在设备实例/硬件 ID 上。App 的 CDC 是复合设备的
子接口 `USB\VID_16D0&PID_117E&MI_00\<UID>` / `MI_01`；如果 bootloader 也保持
VID/PID/UID/IAD/接口号不变（只是少了 vendor interface 2），Windows 会把它当作**同一个
CDC 子设备**，COM 口号和 usbser 绑定都得以保留——复位后 `rmc` 用**同一个 `--channel COMx`**
重开即可。若改成单功能 device class `0x02`（不带 IAD），设备实例会变成新的，Windows
通常会给一个新 COM 号，`rmc flash` 的「同一 channel 贯穿 App→bootloader→App」就断了。
**这是推断，需在 Windows 上实测**；若测得仍换号，退路是保留 interface 编号/身份再排查，
或在 `rmc` 里允许换 channel（但至少不移植 vendor interface）。产品字符串可改成
"CyberBeast Bootloader"（不影响绑定）。

### 2.2 Bootloader 里的 SLCAN：只移植 codec + 写一个精简服务端

- **直接用 App 的纯逻辑** `Core/Src/slcan_codec.c` + `Core/Inc/slcan_codec.h`（`slcan_decode`、
  `slcan_encode`、DLC/长度表；不依赖 USB/FDCAN，可主机单测）。这是「仍然用 CAN」的关键：
  SLCAN 只是把 8 字节 CAN 帧包成 ASCII 文本的传输外衣。
- 新写 `OpenBootloader/Target/usb_slcan.c/.h`（精简版 `slcan.c`，**不带** App 的 FDCAN 总线
  路由、CyberBeast/legacy 注入、`can_send_frame` 回显等）：环形字节缓冲、按 `\r`/`\n`
  分行、`slcan_decode`、`slcan_encode`、`s_open` 状态、命令应答、单包 CDC IN 发送。
  需要的命令（`rmc` 的 `SlcanBus` 初始化实际会发）：
  - `C`（关）→ `\r`；`S6`（500 kbit/s）→ 接受并回 `\r`，其它速率码 → `BEL`（bootloader 固定
    500 kbit/s，和 CAN bootloader 不一致时应拒绝）；`Y*` 可忽略/接受（Classic 无数据域）；
    `M0`、`A1` → `\r`；`O` → 打开通道并回 `\r`；闭合/未打开期间丢帧。
  - `t<3 hex id><1 hex len><data>`（11 位标准帧）→ 送入虚拟 CAN 接收队列；`T...` 扩展帧
    不是 bootloader CAN 协议用的，可拒绝/丢弃。`V` 可回 `Vx.y.z\r`，`E` 可回假错误码，
    `L` 可作为只监听或 BEL；`rmc flash` 不依赖这些。
  - 主机发来的帧不做回显（App 的 SLCAN 对本地投递也不回显；`SlcanBus.recv` 只等应答帧）。
- 响应方向：bootloader 的 CAN 协议调 `OPENBL_FDCAN_SendByte(S)` 时，把帧放进待发虚拟
  CAN 帧队列 → `slcan_encode` → 文本进 CDC 发送环 → `slcan_poll()` 以 EP1 IN 一次一个
  包（≤63 B）发；`packet_sent` 模式照搬 App。SLCAN 行很短（标准帧最多 5+16+1≈23 B）。
- **不要**把主机帧转发给 FDCAN2 再指望它回到 bootloader：那需要真实总线 ACK（单节点会
  错），而且要在 USB 和 FDCAN 之间绕一圈。虚拟总线在帧层面直接投递即可；FDCAN2 物理路径
  仍可独立保留给外部 CAN 适配器（见 2.3）。

### 2.3 接进现有 CAN 协议：在 `fdcan_interface.c` 加「虚拟帧源」

`openbl_fdcan_cmd.c`（全部命令：GET/GET_VERSION/GET_ID/READ/WRITE/ERASE/GO/...，约 585 行）
**原样不动**——它只调用下面 6 个接口函数。在 `fdcan_interface.c` 里为这些函数加一个
「帧源」分支：物理 FDCAN2（原逻辑）或 CDC-SLCAN 虚拟源（新逻辑）：

| 现有 FDCAN 接口函数 | 虚拟源下怎么做 |
|---|---|
| `OPENBL_FDCAN_ProtocolDetection()` | 先 `usb_slcan_poll()`（处理 C/S6/O 等，必须：主机在发 SYNC 前要先开 SLCAN 通道），再检查物理 FDCAN FIFO（原逻辑，优先），没有再检查虚拟接收队列里是否有 `Data[0]==SYNC_BYTE` 的帧；命中则定帧源=VIRTUAL、置 `RxHeader.ID`/`TxHeader.ID`、回 `ACK_BYTE` 并返回 1 |
| `OPENBL_FDCAN_GetCommandOpcode()` | 虚拟源时：循环「`usb_slcan_poll()` + `OPENBL_IWDG_Refresh()`」直到虚拟接收队列有帧；弹出后填 `RxHeader.ID`/`RxData`（同 `FDCAN_GetRxMsg`），后面的命令解析/SYNC 重放逻辑照旧；返回 ID |
| `OPENBL_FDCAN_ReadByte()` / `ReadBytes()` | 虚拟源：等待并弹出**下一帧**（等待里同样 poll SLCAN + 喂狗），返回/整帧拷出 8 字节；语义与硬件版一致 |
| `OPENBL_FDCAN_SendByte()` / `SendBytes()` | 虚拟源：以当前 `TxHeader.ID` 把 1..8 字节数据封成 11 位标准帧，编码 `t%03X%X...\r` 进 CDC 发送队列（不等硬件 TX）；硬件版原样 |

- 实现上可以加 `static uint8_t can_source = NONE/HW/VIRTUAL`，在 `ProtocolDetection` 里
  锁定；latch 沿用现有 `OPENBL_InterfaceDetection()`，**不需要注册新的 OpenBootloader
  接口**（仍然是 FDCAN/CAN 协议接口，只是帧从 CDC-SLCAN 来）。`openbl_core.c`、
  `app_openbootloader.c` 的接口注册（FDCAN + IWDG）可以不改。
- **轮询点很关键**：一旦 SYNC 被检测到，`OPENBL_ProtocolDetection()` 会进入
  `OPENBL_CommandProcess()` → `GetCommandOpcode()` 的阻塞等待，主循环其它代码不再执行。
  所以 `usb_slcan_poll()` 必须放进上面所有「等帧」循环（包括 `ReadByte(s)` 等数据阶段
  的等待）里，同时 `OPENBL_IWDG_Refresh()` 也不能漏。`usb_slcan_poll()` 只做环形缓冲
  搬运/行解析/发包，不写 Flash；写 Flash 仍在原有命令处理里（USB 中断照常人照收，只是
  NAK 到主循环恢复）。
- 物理 FDCAN2 与虚拟 CDC 同时可用时的仲裁：沿用「首个有效 SYNC 锁定」——物理 FIFO
  优先检查（保持原 CAN 行为），否则虚拟；锁定后只服务该帧源。若产品希望 USB-CDC
  与物理 CAN 任意切换，需要更动核心为非阻塞 polling，第一版不必。
- **App 侧零改动**（除去可选文案）：进 bootloader 的动作已与传输无关，`rmc` 通过 App
  的 SLCAN CDC 调 `action.enter_bootloader_mode` 即可（`rmc` 默认就是 slcan 接口）。

### 2.4 CDC 上具体跑什么命令（与 App 的 slcan 一致）

主机 `SlcanBus(channel, 500000, fd=False)` 的初始化序列是：
`C\r` → `S6\r` → `M0\r` → `A1\r` → `O\r`，然后 `send(id, data, extended=False)` 发
`t<3hexID><1hexLen><DATA>\r`，`recv()` 以 `\r` 切行，忽略非帧行（如 `\r`），解析 `t`
（标准）/`T`（扩展）/`D` 等。bootloader 的 SLCAN 服务端应满足：

- 未打开通道时只有 `C/S/Y/M/A/O/V/E` 生效，帧丢弃；`O` 成功后设置打开态并回 `\r`；
  重复 `C`、`S`、`M`、`A` 按 App 行为回 `\r`（`S` 速率不符或非法参数回 `BEL`）。
- `t` 行的 ID 是 3 位十六进制（0x000..0x7FF）、len 1 位（0..8）、data 最多 16 个 hex 字符；
  其它长度/字符/溢出按 `slcan_codec` 的 `SLCAN_CMD_BAD` 丢弃（或 BEL）。行缓冲按
  `SLCAN_LINE_MAX`（含 FD 的 64B 空间，可简单沿用）开。
- `ACK/NACK/SYNC` 等完全由 CAN bootloader 协议产生，SLCAN 层不解释 ID/数据、不改协议。
- USB reset、`C`、重新 `O` 时清空收发队列/行缓冲/通道状态；重新握手（再发 `SYNC`）要能
  恢复，和 CAN 路径一样。
- 主机侧对命令应答超时：`rmc` 默认 1 s，擦除 `erase_timeout=120 s`；bootloader 的命令
  处理时长与 CAN 时相同（同一命令逻辑），SLCAN 只是换传输。

### 2.5 启动窗口、恢复与跳转

- **正常升级（App 发起）没超时问题**：magic 让 `force_bootloader=1`，bootloader 永久停，
  等 Windows 重新枚举 CDC、`rmc` 重新打开同一 COM、发 SLCAN 初始化命令和 SYNC。
- **冷启动/砖机恢复**：`rmc recover --interface slcan --channel COMx` 需要在 bootloader
  只有 200 ms 的窗口内打开 COM 并发 SYNC，而 USB 枚举 + Windows 加载 usbser/打开端口
  可能超过 200 ms。建议：
  1. 在 `main.c` 的 200 ms 判断里，如果 USB 已 enumerated/configured，就延长等待（例如
     1–3 s）；更好的是记录 CDC 的 `SET_CONTROL_LINE_STATE`（主机 `serial.Serial` 打开
     端口时 DTR 置位）——**看到 DTR 才算主机真的打开了升级串口**，此时可以一直等 SYNC；
     只枚举/加载驱动不算升级请求，超时后仍跳 App（否则插着 USB 上电永远不启动 App）。
  2. 可选：跳 App 前检查 App 向量（SP/PC 是否在合法范围），明显是空片/坏镜像时留在
     bootloader 等主机，避免盲跳进坏镜像。
  3. `rmc recover` 的 slcan 路径在 COM 口尚未出现时不能先 `SlcanBus()`（`serial.Serial`
     会直接失败）；需要「等这个 VID/PID 的端口出现/能打开 → 打开 → 发 SYNC」的重试循环。
- **跳转 App 前关 USB**：`OPENBL_FLASH_JumpToAddress()` 现在只 `OpenBootloader_DeInit()` →
  `System_DeInit()`（`RCC_DeInit()` + 停 SysTick），没有关 USB IRQ/端点/上拉。要在跳转前
  加 USB 清理：关 `USB_FS_LP_IRQn`/`WKUP`、清 pending、断开 D+ 上拉（必要时 `PowerOff()`），
  再跳。否则残留 USB 中断/端点状态可能干扰 App 的 `MX_USB_Init()`。
- **IWDG**：bootloader 主循环已喂狗；但锁到接口后主循环不再走到顶部，`GetCommandOpcode`/
  `ReadByte(s)` 的等待循环必须像现有 FDCAN 代码那样 `OPENBL_IWDG_Refresh()`；`usb_slcan_poll()`
  的等待/发包循环也要喂。App 上电就开 IWDG（~4 s），软复位后仍在跑。
- `cmd_flash` 的 `RESET_SETTLE=0.8 s` 在 USB-CDC 重枚举时可能不够：建议 `cmd_flash` 在
  `entered` 后对 `open_bootloader_bus()` 包一个「打开失败/端口不存在就短重试」的循环
  （例如最多 ~5 s，0.1–0.2 s 间隔），再让现有的 `_sync_with_retry` 握手；这样不用改
  `rmc.ota` 的 CAN 协议逻辑。`_post_flash_check` 的 `connect` 已有 6 s 重试，但 `--channel`
  仍需是同一个 COM。可选：`rmc` 识别「bootloader CDC 也是 slcan」的 COM 口并自动换号。

### 2.6 大小与构建

- 当前 bootloader（Keil ARMCC5）Code 10068 + RO 600 + RW 268 ≈ 10.7 KB，32 KB 分区还有
  ~21 KB 放 Code+RO。
- App 的 USB 栈（不含 `endpoint_usb.o`）在 robot_mc 的 GCC 构建里，`arm-none-eabi-size -A`
  汇总约 **6.98 KB text + 0.22 KB rodata + 0.38 KB RW-data**（约 7.6 KB 闪存占用；
  `usb*.o` 六个文件 + `usbfsd_*.o` 六个文件）。加上 `slcan_codec.o`（纯逻辑，估计 1–2 KB）
  和 `usb_slcan.c`/`usb_interface` 胶水（估计 1–2 KB），预计合计 19–21 KB，仍在 32 KB
  内，余量约 9–11 KB；**这是 GCC 数字，ARMCC5 产物必须首次构建后用 map 核对**。
  scatter/链接区不动。
- RAM：USB 缓冲 + SLCAN 收发环（几百 B–1 KB）+ 虚拟帧队列，bootloader ZI 约 9.1 KB
  （144 KB 总 RAM，`RW_IRAM1` 上限 `0x20023FF0`，magic 那 16 B 不动），很宽裕。PMA 1 KB
  是 USB 外设专用。
- Keil 工程新增：usbfsd 6 个 .c + include 路径、USB 设备层 6 个 .c（改造版）、
  `slcan_codec.c`、新的 `usb_slcan.c` 等。App 的 Keil 是 AC6，OpenBootloader 是 ARMCC5；
  驱动是 C99 风格且工程 `uC99=1`，预计可过，但编译冒烟是第一步。若超 32 KB，先看 map：
  可去掉完全没用到的 FD 支持表/未用字符串/CDC 不需要的端点回调；保留 interface 0/1
  的 CDC 描述符和序列号逻辑（COM 口身份复用靠它们）。
- `openbootloader_conf.h` 的 `INTERFACES_SUPPORTED` 现为 5，已用 2（FDCAN、IWDG）；本方案
  不新增 OpenBootloader 接口注册（仍走 FDCAN/CAN 命令层），所以不用改它。若选择独立
  SLCAN 命令接口（复制 `openbl_fdcan_cmd.c`）则需注册，但**不推荐复制协议逻辑**。

## 3. 风险与注意点（汇总）

1. **COM 口号是否复用**：取决于 Windows 设备实例/硬件 ID。保持 App 的 CDC 复合描述符
   （IAD、interface 0/1、VID/PID、UID 序列号）是办法；实测确认 App→bootloader→App 复位
   后 `--channel COMx` 仍可用。若不行，需 `rmc` 在重枚举后换 channel 或用户手工指定，
   但不影响「CDC-SLCAN 虚拟 CAN」的方案本身。
2. **枚举 ≠ 升级请求**：不能因「USB 已配置」就永久不跳 App（开发板插 USB 上电要正常启动），
   200 ms 冷启动窗口的延长要配合主机打开端口（DTR）/自身 App 镜像无效等条件；正常
   `action.enter_bootloader_mode` 路径由 magic 保底，无此问题。
3. **轮询/喂狗**：`usb_slcan_poll()` 必须放在初始检测主循环和所有阻塞等帧循环里；否则
   要么 SLCAN 的 `C/S6/O` 初始化都没人处理，要么应答卡在发送环；IWDG 同样要喂。
   不要把这些放进 USB ISR——中断只做字节入环/端点标志。
4. **跳转前关 USB**：见 2.5，现有 `JumpToAddress` 不处理 USB。
5. **双帧源仲裁**：物理 FDCAN2 与 CDC-SLCAN 共用同一套 CAN 命令状态机时，首个有效
   SYNC 锁定帧源（物理优先）；锁定后另一个源被忽略直到复位。如果 CAN 总线上有别的
   节点冒出 0x128/0x7F 可能抢锁（概率低）；可考虑只在 `force_bootloader` 或 USB 通道
   明确打开时优先虚拟源，需按产品取舍。
6. **App 的 `usb_proto` 必须是 SLCAN**（默认 1）才能通过 App 的 CDC 调 endpoint 并进入
   bootloader；若用户改成 native，需要先恢复或用其它传输调用动作。
7. **Flash 安全**：仍不能 mass erase；USB 新路径不要暴露 mass erase/保护命令（沿用
   现有 CAN 命令集即可，`rmc flash` 只用 GET/GET_VERSION/GET_ID/READ/WRITE/ERASE/GO）；
   `rmc` 的 `validate_image()`/`validate_pages()` 继续保证不碰 bootloader/配置页；
   可选在 bootloader 端也限制 App 区地址。配置页 A/B `0x0807C000/0x0807E000` 不能擦。
8. **SLCAN 细节**：大小写、CR/LF、`BEL` 应答、行/环溢出、`C` 之后清状态、`O` 之前丢帧；
   `SlcanBus._cmd` 用 `BEL` 判定拒绝命令，所以错误速率/非法命令要回 `BEL`（或至少不要
   返回错误帧）。帧行须以 `\r` 结束。CDC IN 一次挂一个包、等 `packet_sent` 再发下一包，
   沿用 App 经验；否则 Windows usbser 驱动流控容易出问题。
9. **硬件**：出货板没 USB 座；USB-CDC 升级只在开发/台架板有效。

## 4. 台架验证清单（实施后）

- [ ] 编译冒烟：Keil ARMCC5 通过；map 确认 bootloader <32 KB、RAM 不碰 `0x20023FF0`；
      scatter 仍 `0x08000000/0x8000`。
- [ ] Windows 枚举：插 USB 只出现 CDC（无 vendor interface/不需要 Zadig）；COM 口与
      App 的同一个；正常上电（无动作）能自动跳 App，App 的 USB 工作正常。
- [ ] 用 `SlcanBus`（或 `rmc --interface slcan --channel COMx tree`）对 bootloader 的
      COM 口做 `C/S6/M0/A1/O` 初始化与 `t` 帧互通；错误速率得到 BEL；`t128...7F` 得到
      `t128...79`。
- [ ] 原始 CAN bootloader 协议逐命令在虚拟总线上过：GET_VERSION/GET_ID、按页擦除、256 B
      写入、回读校验、GO；可用 bootloader 仓库的 `blcan.py`（slcan 接口）或直接
      `rmc.ota.Bootloader(SlcanBus(...))`。
- [ ] App 发起全流程：`rmc --interface slcan --channel COMx flash <fw>`（或默认参数）
      → 应答先回、约 0.5 s 后复位 → 同一 COM 口重新出现 bootloader CDC → SYNC →
      擦/写/校验/GO → 重连 App。`system.prefs_loaded=true`、`prefs_sequence` 不变、
      `config.gr/m_zero` 与标定 LUT 保留、描述符 CRC 自检通过（同 CAN OTA 检查）。
- [ ] 物理 CAN 回归：外部 CANable/PCAN 的 `rmc flash` 仍工作；同时插 USB 与物理 CAN
      时首个有效 SYNC 锁定一侧，另一侧超时。
- [ ] 写入中断线/拔 USB：bootloader 仍喂狗不重启；重插 CDC 后重新打开 COM 发 SYNC 能继续。
- [ ] 擦写中途掉电：重新上电后 `rmc recover --interface slcan --channel COMx` 能在窗口/
      DTR 延长窗口内抓住并恢复（记录插 USB 上电到 App 的额外延时）。
- [ ] IWDG：停在 bootloader >4 s、命令间暂停 >4 s、单页擦除期间不意外复位。
- [ ] 跳转后 App 的 `MX_USB_Init()` 正常，无残留 USB 中断/端点状态；反复 OTA 3 次仍正常。
- [ ] `action.enter_bootloader_mode` 仍要求门极关闭；OTA 后 App 运行正常、不残留故障。

## 5. 备选/已否决路线

| 路线 | 结论 |
|---|---|
| App 的 vendor interface 2 + `rmc --usb flash` 新协议（上一版方案） | 用户已明确否决；还要新写 USB bootloader client 和 WinUSB/Zadig 依赖。 |
| 标准 USB DFU class（`dfu-util`） | 需自己实现 DFU 状态机/描述符，主机也不是现有 CAN 协议工具；与「仍用 CAN 协议」不符。 |
| USB CDC 虚拟串口 + ST USART OpenBootloader 协议（`openbl_usart_cmd.c`） | 协议不同、逐字节 ACK、吞吐低；也没有 CAN 协议的一致性。 |
| 把 SLCAN 帧转发到 FDCAN2 外设再等 bootloader 收 | 单节点没有 ACK，会 bus-off；虚拟总线在帧层直接投递即可，不要绕物理外设。 |
| ROM DFU（`action.enter_dfu_mode`） | [DEV.md](../DEV.md#L985-L989) 已记录：装了 OpenBootloader 的本板上不可靠。 |

## 6. 建议实施顺序

1. 把 App 的 USB 设备栈搬进 bootloader，改成 CDC-only 描述符并保持 App 的 CDC 身份
   （VID/PID/UID/IAD/interface 0-1）；验证 Windows 枚举、COM 口号复用、正常跳 App。
2. 复制 `slcan_codec.c/.h`，写 `usb_slcan.c` 的 `C/S6/M0/A1/O/t` 处理与 CDC 收发环；
   用 `SlcanBus` 或 pyserial 验证 INIT 顺序、`t` 帧往返。
3. 在 `fdcan_interface.c` 加虚拟帧源分支（6 个接口函数），首先通 SYNC/GET_ID/GET_VERSION；
   再通 erase/read/write/GO。`openbl_fdcan_cmd.c`、`openbl_core.c` 不动。
4. 接上 `rmc`：先验证现有 `rmc --interface slcan --channel COMx flash <fw>`；在
   `cmd_flash` 的 bootloader 打开处加重枚举重试、`cmd_recover` 加等待 COM 出现；
   bootloader 加 DTR/延长窗口、跳转前 USB 清理。
5. CAN OTA 回归、断电/断线/重复 OTA 测试；更新 DEV/USER/发布检查表。

## 7. 实施记录（2026-12-22）

已落地（`D:\projects\cheetah\OpenBootloader`）：

- 新增 `Drivers/n32h47x_48x_usbfsd_driver/**`（从 robot_mc 复制）。
- 新增/改造 `OpenBootloader/Target/` 下的 USB 设备层：`usb.c`（时钟/引脚/中断/跳转前
  `USB_CDC_DeInitForJump()` 清理）、`usb_desc.c/.h`（**CDC-only** 描述符；IAD + interface
  0/1；VID/PID/UID 序列号沿用 App；product 改为 `CyberBeast Bootloader`；
  CONFIG 描述符长度 75 有编译期检查）、`usb_prop.c/.h`（去掉 vendor/slcan App 依赖，
  `SET_CONTROL_LINE_STATE` 记录 `usb_cdc_dtr`）、`usb_endp.c`（EP1 IN / EP3 OUT 回调）、
  `usb_istr.c/.h`、`usb_pwr.c/.h`、`usb_conf.h`。
- 新增 `OpenBootloader/Target/usb_slcan.c/.h`（精简 SLCAN 服务端 + 虚拟 CAN 帧队列；
  C/O/L/S/Y/M/A/V/E + 11 位标准 `t` 帧；只接受 S6(500 kbit/s) 开通道；帧队列 64 项、
  USB RX/TX 环 2 KB；主循环/等帧循环里 `usb_slcan_poll()`）；复制 `slcan_codec.c/.h`
  （纯编解码）。
- `OpenBootloader/Target/fdcan_interface.c`：在 6 个帧 I/O 函数里加虚拟帧源分支
  （`CAN_FRAME_SOURCE_FDCAN/SLCAN`，首个有效 SYNC 锁定，物理 FIFO 优先；
  `SendBytes` 把 FDCAN DLC 常量解码成 1..8 字节）；`openbl_fdcan_cmd.c` 未改。
- `OpenBootloader/App/app_openbootloader.c`：`OpenBootloader_DeInit()` 先调
  `USB_CDC_DeInitForJump()`（关 USB IRQ、清 pending、`PowerOff()`、断 D+ 上拉）再
  `System_DeInit()`。
- `Core/Src/main.c`：`NVIC_PriorityGroupConfig(NVIC_PriorityGroup_4)`、`OpenBootloader_Init()`
  后 `MX_USB_Init()`；无 magic 时在 200 ms 基础上：USB 已枚举（`bDeviceState != UNCONNECTED`）
  给 `BOOT_USB_GRACE_MS=1500 ms` 额外窗口，`usb_cdc_dtr` 置位（主机打开 COM）则一直等
  SYNC；`force_bootloader`（App magic 进入）永远等。
- `Core/Src/n32h47x_48x_it.c`：加 `USB_FS_LP_IRQHandler`/`USB_FS_WKUP_IRQHandler`。
- `MDK-ARM/OpenBootloader.uvprojx`：加 usbfsd 驱动组/源文件、USB/SLCAN 源文件、
  include 路径。

已落地（`D:\projects\cheetah\robot_mc`，`rmc` 主机侧）：

- `tools/rmc/rmc/ota.py`：新增 `open_bootloader_bus_wait()`：在给定秒数内反复
  `open_bootloader_bus()` + `Bootloader.sync()`，失败关闭旧 bus；`channel=None` 时
  每次重新 `guess_can_channel("slcan")`，用于 USB-CDC 复位后的重枚举 / recover 等 COM
  出现。
- `tools/rmc/rmc/cli.py`：`cmd_flash` 在「进过 App + interface=slcan」时用上述等待函数
  （默认 5 s）再继续原有 CAN OTA；`_erase_config_via_bootloader` 同样；`cmd_recover`
  对 slcan 改为等 COM 出现并 SYNC（允许不写 --channel）；`--port/--usb` 仍明确拒绝
  （它们不是 SLCAN 虚拟 CAN 通道），错误文案指向 `--interface slcan --channel COMx`。
- `tools/rmc/rmc/shell.py`：`flash()`/`erase_config()` 的 slcan 路径也用等待函数。
- `tools/rmc/tests/test_ota.py`：+2 个 host 单测（重试 open/sync、自动解析 channel）。

构建/测试结果（本机）：

- Keil ARMCC 5.06u7：`N32H473` target 0 Error / 0 Warning；
  Code=20376 RO-data=1284 RW-data=736 ZI-data=14440（flash 约 22.4 KB < 32 KB，余量约
  10 KB）。产物：`MDK-ARM/N32H473/LION_H473_Bootloader.hex`。
- 本机临时 host 仿真（GCC，usb_slcan.c + slcan_codec.c + 桩 USB）：C/S6/M0/A1/O 握手、
  `t12817F` 入虚拟队列、`usb_slcan_can_tx` 回 `t128179\r`、零长度帧、扩展帧丢弃、
  非 S6 位率在 O 时回 BEL、S6 后可重新打开 —— 全部通过。
- `tools/rmc/tests`：162 passed。
- **尚未做**：真实板 USB 枚举/COM 口号复用、Windows 驱动、实际刷写与恢复。需按第 4 节
  台架验证清单由用户在硬件上确认；如有问题先看 `BOOT_USB_GRACE_MS`、
  `usb_cdc_dtr`（主机是否在打开 COM 时置 DTR）、Windows 是否给同一 COM 口。

### 实施后首个台架问题与修复（2026-12-22）

用户烧录后在 Keil/J-Link 调试时看到停在 `system_n32h47x_48x.c:513`
（`__SYSTEM_DELAY_US(1000)` / DWT_CYCCNT 等待循环），未进 App。用 Keil 调试器读寄存器
与反汇编确认：根因是 OpenBootloader 仓库里 N32 `GetUID()`
（`Drivers/n32h47x_48x_std_periph_driver/Src/n32h47x_48x_dbg.c`）的复制版本比 App 的
多一个 `num++`：循环每次实际写 5 个位置，UID_LENGTH=12 时写 UIDbuf[0..13]（越界
2 字节）。ARMCC5 的 `Virtual_Com_Port_BuildSerial()` 栈布局把 `uint8_t uid[12]` 放在
保存的 LR 之前，越界两字节把返回地址改成 UID 字节 → 返回时跳到非法地址 →
HardFault → `HardFault_Handler()` 调 `NVIC_SystemReset()` → 反复复位；调试器采样/
单步看到的多是复位后 SystemInit 里的 1 ms DWT 延时循环，误以为卡死。（App 的
`Core/Src/system_n32h47x_48x.c` 同逻辑 `GetUID` 本来只有 3 个 `num++`，正确；问题只在
bootloader 的旧 SDK 拷贝里。）

修复：把 bootloader 的 `GetUID()` 改为按 4 字节步进、只写 12 字节；同时把 `usb_desc.c`
的局部 `uid[12]` 扩大为 `uid[16]` 留余量。重新编译烧录后，在 Keil/J-Link 下从 main
运行 2 s 停下，PC 已在 App 区（0x08021FB6），不再复位。之后继续按第 4 节测试
USB-CDC 枚举与 OTA。

### 第二个台架问题：GO 后串口断开（2026-12-23）

第一次 `rmc flash` 写入和回读校验都 100% 通过，但在 `ota.py` 的
`Bootloader.go()` → `expect_ack(CMD_GO, "go:start")` 抛
`serial.SerialException: ClearCommError failed (PermissionError(13, ...))`。

原因：虚拟 CAN 的 `SendByte` 只是把 SLCAN ASCII 行放进软件 TX ring；
`OPENBL_FDCAN_Go()` 发完两帧 ACK 后立刻 `JumpToAddress` →
`OpenBootloader_DeInit()` → `USB_CDC_DeInitForJump()` 断开 USB，ACK 还没出
EP1 IN（或主机还没读走），COM 口句柄就因 USB 复位/重新枚举而失效。PC 侧
`SlcanBus.recv()` 直接让 `SerialException` 冒出，CLI 的 `except EpError` 接不住。

修复（两边都要）：

- **bootloader**：`usb_slcan.c/.h` 新增 `usb_slcan_flush()`，在
  `OpenBootloader_DeInit()` 里、`USB_CDC_DeInitForJump()` 之前调用。它把 TX ring
  抽干并等最后一个 EP1 IN 完成（`packet_sent` 由 `EP1_IN_Callback` 置位），再给
  主机约 30 ms 读走；整段上限 250 ms、期间喂 IWDG；`bDeviceState != CONFIGURED`
  或无排队数据时立即返回，不影响普通跳转。
- **host**：`transport/can.py` 的 `SlcanBus.recv()/send()` 把串口异常转为
  `SlcanDisconnected(EpError)`；`ota.py` 的 `Bootloader.go()` 捕获 GO 之后发生的
  `SlcanDisconnected`（记日志、视为已跳转），真正是否回到 App 由后续
  `_post_flash_check` 重连 App 判定。

验证：bootloader 重编 `Code=20516`、0 Error（2 个既有未用变量 warning）→
`tools/flash_jlink.py --bin ... --base 0x08000000` 烧到 0x08000000、回读一致 →
连续两次 `rmc flash Keil\Objects\robot_mc.hex` 均 exit 0；第二次日志：
“已跳转到 0x08008000 / 升级完成 … 回读校验 通过，耗时 9.2 s /
新固件 : 1.1.5  prefs_loaded=True  prefs_sequence=23”。`tools/rmc/tests`：164 passed。

### rmc 0.6.0 与网页版对齐（2026-12-23）

- `rmc` 版本从 0.5.2 升到 **0.6.0**（`tools/rmc/rmc/version.py`、README 示例、CHANGELOG）；
  `--wait 0` 现在在进过 App 的 slcan 路径也真正只试一次（原先把 0 当成默认 5 s）。
- 网页版 `tools/rmc/web` 原来照抄旧限制（“控制器 USB 直连不能 OTA”）。现在
  `slcan.js` 增加 `subscribeDrop()` + `reopenSlcan()`：设备重新枚举后按 200 ms
  重试 `open`（最多 8 s）。**Chrome 的旧 `SerialPort` 句柄在设备重枚举后会永久
  `open()` 失败**（实测报 `Failed to execute 'open' on 'SerialPort': Failed to open
  serial port.`），所以每轮先用 `navigator.serial.getPorts()` 找同 VID/PID 的新句柄，
  旧句柄只作 Firefox/普通 UART 的回退；`ota.js` 的 `Bootloader.go()`
  在端口已关时容忍 GO 后的 ACK 丢失；`firmware.js` 检测 App 进 bootloader 后是否掉线
  （1.5 s）来区分“控制器自带 CDC”与独立适配器，直连时在 bootloader 500 kbit/s 下
  重新 open 同一 SerialPort，成功后用 `ctx.reconnect` 重试重开 App、重新扫描；
  `main.js` 的 `ctx.reconnect` 也加了 8 s 重开重试。
- Web 单元测试（`node --test`）：50 passed；新增“掉线后同一 SerialPort 重开重试”、
  “Chrome 重枚举后旧句柄失败 → 用 getPorts() 新句柄”和“GO 后断开视为已跳转、
  独立适配器超时仍报错”。**真实浏览器 + 板子的直连网页 OTA
  尚未由用户台架确认**（CLI 直连 OTA 已两次通过）；需要在 Chrome/Edge 的 Web Serial
  里验证 App→bootloader→App 两次重枚举后的自动重开。

### 第三个台架小问题：升级成功后的自动重连（2026-12-23 10:05）

用户测到两次刷机都成功（getPorts() 新句柄的修复有效），但升级完成后 1.5 s 内出现
“串口读失败：The device has been lost. / 串口断开”，然后立即“固件已写入，但没能
自动重连 App”。原因是旧代码在 `finally` 一开始就把 `port.onDisconnect` 恢复成
main 的处理函数：GO 后 CDC 掉线正好发生在这 1.5 s 等待里，main 的 `onDisconnect`
执行 `resetConnection()` 把 `store.state.port` 清空，后面的 `ctx.reconnect()` 读
不到 port，马上返回 false。修复：`onDisconnect` 一直保持摘下状态，等
`await ctx.reconnect()` 真正重连成功后（失败分支在 finally 末尾）才恢复。

### 代码 review 收尾（2026-12-23）

- **Web 直连 `action.reboot`**：`tree.js` 重启路径原先没摘下 `onDisconnect`，2.5 s
  等待期间 CDC 重枚举会清掉 `store.state.port`；现在与 OTA 一样在等待/重连期间
  暂摘 `onDisconnect`（finally 恢复），并检查 `ctx.reconnect()` 返回值，失败时
  显示「重连失败，请重新点连接」而不是伪报成功。
- **USB bus reset 竞态**：`Virtual_Com_Port_Reset()`（中断）改为
  `usb_slcan_on_usb_reset()` 置 pending，`usb_slcan_poll()` 在主循环开头执行
  `usb_slcan_reset()`；避免中断在 `pump_tx()` 的 `USB_Send_DATA()` 和
  `tx_tail += n` 之间清索引、主循环又把过期值写回。重编烧录后又用 `rmc flash`
  完整刷了一次（exit 0，9.0 s）。
- **WebSerial 句柄选择**：`reopenSlcan()` 第一轮先试原缓存句柄，失败后才走
  `getPorts()` fresh 句柄（刷新后每轮 fresh 优先，无 fresh 时仍重试缓存以兼容
  Firefox/UART），避免把独立适配器切换到同 VID/PID 的其它已授权端口。
- 用户已台架确认网页直连 USB-CDC OTA 完整流程（两次刷机 + 自动重连）正常；
  web 单测现为 51 passed。
