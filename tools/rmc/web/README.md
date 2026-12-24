# 网页版 rmc（`tools/rmc/web`）

浏览器里的上位机：用 **WebSerial + SLCAN** 直接连 CAN，跑 **CYBERBEAST** 协议，
把 `rmc` 的参数访问层（描述符 / endpoint 读写 / 动作 / 备份 / OTA）搬到纯前端。

- **纯静态**：没有后端、没有构建步骤、没有 npm 依赖（`package.json` 只为 `type: module` 与 `node --test`）。
- **协议逐位对齐** `tools/rmc/rmc/`：29-bit ID、`PARAM_READ/WRITE`（>4 字节分段 + 写后读回）、
  描述符 `0x24/0x25` 分片 + CRC16、动作用读触发、MIT/CSP/CSV/TORQUE/CURRENT 控制帧、Mit 响应与心跳解码、
  OpenBootloader OTA（11-bit 帧 / 500 kbit/s / SYNC `0x128`）。
- **演示模式**：`?demo=1` 用内置假设备，无硬件也能走完所有页面（也用于自动化测试）。

## 快速开始

```bash
# 本机预览（自带正确的 .mjs MIME，Windows 上别用 python -m http.server）
python tools/rmc/web/serve.py --port 8000
# 浏览器打开 http://localhost:8000/?demo=1
```

没有硬件先看界面：点「演示」。真机：点「连接」（只支持 CANable / SLCAN 适配器），
选中适配器的串口，页面自动 `V → S8 → O` 握手、扫描总线 2 s、下载选中节点的描述符
并显示设备信息——这一整套要 3~6 s，期间有等待遮罩并显示当前阶段（打开适配器 /
扫描总线 / 描述符 x/y B / 校验 CRC / 读设备信息），不要重复点击。

> WebSerial 只在 **Chrome / Edge**（Chromium ≥ 89）且页面处于**安全上下文**时可用：
> `https://…` 或 `http://localhost`（`127.0.0.1` 也算）。用局域网 IP 的 http 页面打不开串口。

## 两种连接拓扑

```
① 直连控制器（开发板，只有一根 USB）
   PC 浏览器 ──WebSerial──> 控制器 CDC（config.usb_proto=1，SLCAN 桥） ──CAN──> 本机 + 总线上的其它节点
   ✅ 新 OpenBootloader（USB-CDC SLCAN）可 OTA：App↔bootloader 时串口断线重枚举，
      页面等设备回来后用新 SerialPort 句柄重开（最多 8 s）。旧 bootloader 的 CDC 不进
      bootloader，直连仍不能 OTA

② 独立适配器（出货板/现场，最稳；旧/新 bootloader 都可用）
   PC 浏览器 ──WebSerial──> CANable / CandleLight ──CAN──> 控制器（1..127）
   ✅ 适配器不随控制器复位，OTA 可用
```

固件前提（出厂默认就是）：

| 参数 | 值 | 说明 |
| --- | --- | --- |
| `config.usb_proto` | `1` | CDC 是 SLCAN；`0`（native 0xAA）网页版连不上 |
| `config.can_prot` | `1` | CYBERBEAST（网页版只支持这一种） |
| `config.can_baud` | 页面上选的速率 | Classic 默认 1 Mbit/s（`S8`） |

三者不匹配时固件对 `O` 回 BEL，页面会提示"速率/协议不匹配"。

## 界面

两个主标签：**控制台**（左运动仪表台、右监视并排，做运动控制时不用来回切换）与
**参数 / 配置**（参数表 + 折叠起来的备份/恢复/恢复出厂）。**固件升级**在顶栏右上角的
灰色小按钮里（用得少，不进标签栏）。日志栏固定高度、内部滚动。

| 区域 | 内容 |
| --- | --- |
| **控制台 · 左：运动仪表台** | 仿 MotorWizard 的仪表化布局：中央主表盘显示当前模式的**实测值**、目标指针和模式名；主表盘下的三个小表盘显示速度/位置/力矩，旁边有状态灯、功率环、模式/错误/电流/温度读数条。底部五个模式导航对应 **速度（CSV）/ 力矩 / 位置（CSP）/ MIT / 电流**，切换时仍会校准 `config.input_mode`。中间的圆形大按钮未运行时一次点击即**自动使能（如需要）并运行**，运行时点击停止下发；失能不能由它一键隐式完成，仍用「手动步进」的失能按钮。目标、限幅、输入整形、下发频率和点动保留在原处，输入框仍是回车/失焦才提交；MIT 模式另外有速度前馈、前馈力矩、刚度 kp、阻尼 kd 四个输入。实时参数在可展开的折叠区（`pos_gain` / `vel_gain` / `vel_integrator_gain` / `pos_ff_gain` / `i_max` / `v_max` / `vel_ramp_rate` / `torque_ramp_rate` / `accel_limit` / `decel_limit` / `can_timeout`）改完**立即生效**（这些端点直接指向设备的配置变量，不需要失能；要固化再点「保存到 flash」） |
| **控制台 · 右：监视** | 勾选任意可读参数 → 周期采样（默认 50 Hz）→ 实时表格 + 每条序列独立量程的 canvas 泳道图（10 s/30 s/60 s/5 min），可导出 CSV |
| **参数 / 配置** | 顶部有**常用操作条**（校准 / 保存到 flash / 重启，带进度显示，见下）；参数表按 `config/telemetry/timing/system/action` 分组；搜索（名字+中文说明）、只看可写；展开即读；编辑后写回并显示真实值（限幅会体现）；动作端点只渲染成按钮（读动作=执行，所以永不进刷新路径），危险动作二次确认并显示 `require` 前置条件；`persist` 有标记；下方折叠区是**备份 / 恢复 / 恢复出厂** |
| **固件**（顶栏小按钮） | CAN OTA（`.bin`/`.hex`、擦除页列表、写入、回读校验、GO）+ 变砖恢复（连续 SYNC 等 200 ms 握手窗口） |

急停按钮常驻顶栏：向 `0xFF` 广播 `0xC0`，锁 `FAULT_ESTOP` 并关栅极（之后要清故障才能再使能）。

仪表盘的读数和量程规则在 `js/ui/gauges.js`：位置表盘的指针只显示折算到
`[-180°, 180°)` 的角度，读数仍显示绝对圈数。转矩实际值优先用 `telemetry.torque`
（400 ms 低频补采），没有该端点时按 `电流 × config.kt × config.gr` 估算；母线电压/
机械功率同样只做低频补采，不放进 50 Hz 控制帧发送路径。

主表盘可以直接操作：**单击表盘设目标，按住拖动实时改目标**（运行中也可用；切换模式
停稳期间禁用）。点击位置按当前表盘刻度映射到目标；位置/MIT 下会把目标取为离**当前
反馈位置**最近的那一圈，拖动转满多圈可连续加/减绝对圈数。拖动直接写入已提交目标，
下一拍（默认 50 Hz → 20 ms）控制帧立即使用，不需要再按回车；输入框仍保留回车/失焦
提交与 Esc 恢复。MIT 模式下位置目标还会夹到线上可表达量程内（输入框数值可见），
且当前位置超出 MIT 量程时不允许用表盘设目标。

**运行中切换模式**：模式导航和 `mv-mode` 始终可切换；若正在下发控制帧，先在原模式下
把目标临时改成零速/零力矩/零电流（位置/MIT 改为当前位置），等实测速度 ≤1 RPM 后停止
下发，再切换 `config.input_mode` 并进入新模式，**不会自动恢复运行**。8 s 内未停稳会
停止下发并失能、取消本次切换。如果已经点过「停止下发」但仍使能且实测速度 >1 RPM，
切模式时会临时启动原模式的停稳帧再减速；停稳过渡中用户按 Stop、失能或急停会**取消**
本次切换、保持原模式，而不是当成已停稳。输入整形的手动选择仍在运行中锁定。
目标/限幅输入框保持回车或失焦提交，按 `Esc` 会取消本次编辑、恢复为已生效值。
控制台标题右侧有「参数 / 配置」「隐藏监视」「收起控制」按钮；节点侧栏
默认收起，顶栏「节点栏」可展开；「收起控制」隐藏目标设置与实时参数，让右侧监视图表
明显加宽（1600 宽屏下实测约 691 → 1210 px）。底部模式栏 sticky 在可视区底部，内容
再长也始终可见。窄屏（≤1240px）打开控制台时默认收起监视面板。

### 参数页顶部的常用操作（校准 / 保存到 flash / 重启）

三个按钮对应 `action.calibrate` / `action.save` / `action.reboot`。`action` 的应答**不带成败位**，
所以三项都用"读状态"判定成败，并在按钮右边显示进度条与文字：

| 按钮 | 进度/判据 |
| --- | --- |
| **校准** | 先检查 `telemetry.mode == 0`（MENU_MODE，否则拒绝并提示先失能）；调动作后轮询 `telemetry.mode`，出现 1（CALIBRATION_MODE）显示"标定中… N s"；回到 0 且 `config.pre_calibrated == true` 才算成功（固件收尾会自动写 flash）；进 `FAULT_MODE` / 结束仍未置位都报失败；180 s 超时 |
| **保存到 flash** | 门极使能（`telemetry.gate_drive`）时直接拒绝（固件会跳过写 flash）；调动作后轮询 `system.prefs_sequence` 是否递增为准（`save_status` 只是"最近一次"的结果，可能停在之前的操作上）；超时 15 s |
| **重启** | 调 `action.reboot`（应答可能来不及回，超时也当已发出）；等 2.5 s 后走顶部的重连流程（重开适配器 → 扫描 → 重新下载描述符）；演示模式只提示"演示设备已复位" |

动作执行期间三个按钮互斥禁用；结束后会把相关的参数行（`pre_calibrated` / `prefs_sequence` /
`r_phase` / `l_d` / `l_q` / `kt` / `save_status`）重新读一次。逻辑在 `js/core/quick.js`
（`tests/quick.test.mjs` 覆盖），UI 在 `js/ui/tree.js`。

### 运动中的目标与参数都是"活的"

- **目标不用重启循环**：开始下发后，每一拍都重新读目标位置/速度/转矩/电流和限幅，
  转着的时候改输入值，**回车或点别处（失焦）** 之后下一拍（默认 50 Hz → 20 ms）
  就按新值下发。改「下发频率」也是立刻按新频率重排定时器。
- **默认值**：连接后/每次切换模式后，速度、力矩、电流目标默认都是 **0**；位置与 MIT
  的目标位置默认是**当前反馈位置**（仅限 MIT 的 `±posMax` 内）；如果当前位置超出 MIT
  量程则不会播种，而是提示并禁止启动 MIT。`读配置` 重读、首次加载完成或同时点击运行
  都不会覆盖用户已经设定的目标；首次加载与并发 load 共用同一个 Promise。
- **为什么要等回车/失焦**：输入 100 时会依次经过 1 / 10 / 100。如果每敲一个字符就下发，
  电机会真的按 1 → 10 → 100 RPM 走一遍。所以输入框只标"待生效"（黄框 + 提示
  "N 个输入框还没生效"），提交后才进目标；点动按钮 / 微调箭头是一次完整操作，立即生效。
  清空或输入非法值再失焦会回退到上一个已生效的值，不会把目标变成 0。
- **MIT / 阻抗模式（0x00）**：发 8 字节命令帧，位置/速度/前馈力矩都是输出端单位；
  位置沿用「目标位置」输入（圈），另外四项为速度前馈 rad/s、前馈力矩 N·m、刚度 kp
  （N·m/rad）、阻尼 kd（N·m·s/rad）。默认 kp=20、kd=0.2；切换到 MIT 时默认目标位置
  是当前反馈，之后使能/运行不会再覆盖用户设定的目标；
  跑之前目标离当前位置超过 20 rad 仍会二次确认。**MIT 的绝对位置目标必须在
  `±pos_max/(2π)` 圈内**（默认 ±1.9894 圈）；超范围会明确拒绝而不是交给 16 位编码静默
  夹紧。当前实测位置超出 MIT 量程时，运行键会被拦住；仅切到 CSP 才能用无饱和绝对位置
  继续控制，或增大 `config.p_max` 扩展 MIT 可表达范围。MIT 模式下的安全停稳在当前位置
  超出量程时改用零刚度、仅 kd 阻尼，避免把夹紧后的位置当作 `p_des` 造成跳变。MIT 帧
  **没有电流限幅字段**，电流由固件
  `config.i_max` 等保护；kp=0 / kd=0 / 前馈力矩=0 时是自由状态。量程编码与固件
  `cb_mit_range` 一致：`p_max=0 → ±12.5 rad`、`v_max/kp_max/kd_max=0 → 1`、
  `mit_tau_max=0 → i_max·kt·gr`；接口在上电/切换时按配置读回，不能把 `mit_tau_max=0`
  当成 5 N·m。
- **为什么位置会显示成 ±1.9894 圈**：MIT `0x00` 响应里的位置只有 16 位，线上满量程
  是 `pos_max = (p_max > 0 ? p_max : 12.5 rad)`；默认 `p_max=0` 时就是 **±1.98944 圈**。
  实际位置超出这个范围后该字段只能饱和在边界，不能当绝对多圈位置用；Classic 心跳的
  `int16` 电机端位置也会在约 ±36.4 圈（GR=9）后饱和。现在控制台每 100 ms 读一次
  `telemetry.position`（float32 输出轴 rad，无此饱和），由 `MotionSession` 覆盖反馈
  位置；表盘、目标播种、差角提示与停稳目标都用它。实测位置只有 **300 ms** 新鲜度
  （`getMeasuredPosition()`）；过期后如果 MIT 响应/心跳位于饱和边界，则把位置标成未知
  （表盘显示 `—` 并警告），不再把 ±1.9894 圈当作真实实测值。位置未知时禁止启动
  CSP/MIT，也不允许拿它生成停稳目标。
- **使能/失能按钮跟着设备的真实状态**（心跳 `axisState == 8`，没有心跳时看 MIT 响应的
  `mode 4..7`）：使能后「使能」变灰、「失能」变亮，反之亦然；设备自己回菜单/进故障时
  （反馈持续 >2.5 s 不在闭环）会自动停发控制帧并在日志里说明。
- **控制模式和输入整形必须配套（硬约束）**，切换模式时先把 `config.input_mode`
  改成该模式的合法值；**改不动就不让切**（模式下拉回退到原值并提示）：

  | 模式 | 允许的 `input_mode` | 不在范围内时改成 |
  | --- | --- | --- |
  | CSP | 1 / 3 / 5 / 10（直通 / 位置滤波 / 梯形轨迹 / S 曲线） | 3 |
  | CSV | 1 / 2（直通 / 速度斜坡） | 2 |
  | 转矩 / 电流 | 1 / 6（直通 / 力矩斜坡） | 6 |
  | MIT / 阻抗 | 1 / 6 / 9（直通 / 力矩斜坡 / MIT 直通） | 9 |

  - 输入整形下拉里只启用当前模式允许的项（其余置灰），手动选不匹配的值会被拒绝并回退；
  - 连上设备 / 读配置时也会对齐一次（设备里的值可能被别的工具改过）；
  - 搞错的后果是"目标给了但环不跟"：CSP 配 0/2 时位置环拿不到设定值，CSV 配 3/5 时
    速度设定被位置滤波糊掉。规则在 `js/core/motion.js` 的 `INPUT_MODE_RULES` /
    `pickInputMode()`（`tests/motion.test.mjs` 覆盖），UI 只是调用它。

### CSP 的位置是**绝对**量（最容易踩的坑）

固件 `cb_apply_pos_values()` 把帧里的角度直接当作 `p_des`（输出轴 rad），
**原点由 `action.zero` 决定**。实测这台关节的绝对位置可以离零很远（例如 70 圈），所以：

- 连接/首次拿到反馈、或切换到位置/MIT 且用户还没编辑目标时，会把目标**播种**成
  当前反馈位置，避免"一按运行就狂转"；「把目标设为当前位置」按钮会读取最新反馈位置
  并在提示里报出圈数，只改目标、不移动电机；
- 提供相对**点动**按钮（±1° / ±10° / ±1 圈），在当前目标上递增；
- 目标旁边实时显示"当前 x 圈，差 ±y rad"；差超过 20 圈时运行前会二次确认；
- 表盘大字标「实测」的是实时反馈位置，橙色才是目标；不用把目标输入框误当成反馈。
  另外，`loadRanges()` 读回 GR 后会清掉加载前用量程不完整的心跳/MIT 响应缓存：旧实现
  在 GR=9 的关节上会用 gr=1 暂存心跳，把 0.221 圈放大成 **1.9894 圈**，随后被目标
  播种和旧版 `enable()` 覆盖逻辑固化成“目标一直是 1.9894 圈”的假象；
- `config.p_max`/`config.p_min` **都为 0 时表示不限位**，界面明确写"软限位关闭（行程不限）"，
  不会拿 MIT 的 12.5 rad 冒充行程——早期版本在量程提示里这么写，让人以为 0.25 圈是
  "附近的合法目标"，实际离当前位置 70 圈。这就是"CSP 不按目标转、找不到规律"的
  真正原因：外环和帧格式都是对的（`tests/csp_probe.mjs` 在真机上 +0.05 圈精确走到），
  错的是"目标该填多少"的默认值。

## OTA 注意事项（务必先读）

- 两种拓扑都能 OTA：独立 CANable/适配器一直在；**新 OpenBootloader（USB-CDC SLCAN）
  直连控制器 USB 也可以**。直连时 App→bootloader 与 GO→App 会让串口消失并重新枚举：
  `firmware.js` 等它回来重开（最多 8 s、每 200 ms 重试）。**Chrome 在重新枚举后旧
  `SerialPort` 句柄会永久 `open()` 失败**（`Failed to open serial port`），所以
  `slcan.js` 每轮先取 `navigator.serial.getPorts()` 里同 VID/PID 的新句柄，再回退旧句柄
  （Firefox/普通 USB-UART）；不需要重新弹权限窗。GO 之后的短暂断线按已跳转处理，
  成功后自动重连 App 并重新扫描。旧 bootloader
  在 bootloader 阶段没有 CDC，直连会在中途断开，仍需独立适配器（错误会提示重连）。
- 页面通过「发出 `action.enter_bootloader_mode` 后 1.5 s 内串口是否掉线」区分拓扑：
  掉了就是控制器自带 USB CDC（等 bootloader 重枚举、以 500 kbit/s 重新打开同一个
  SerialPort）；没掉就是独立适配器（照旧切 `S6`）。bootloader 的 SLCAN 只接受 500 kbit/s
  (`S6`) 和 11-bit 标准帧。
- 只擦写 App 区（`0x08008000..0x0807BFFF`）；两页配置（参数/零点/标定 LUT）不会被擦。
- 镜像范围在浏览器里先校验（低于 App 基址或碰到配置页直接拒绝）。
- 变砖恢复：适配器保持 500 kbit/s 连续发 SYNC，点「开始恢复」后给板子上电/复位。
- **擦除/写入/回读都会"重新握手 + 重试"**（与 `rmc/ota.py` 的 `_erase_with_retry` /
  `_write_chunk` / `_verify_chunk` 对齐）：台架实测刚进 bootloader 的第一个 erase 经常
  ACK 超时并把 bootloader 踢出升级模式，只重试首次 SYNC 是不够的。擦除失败默认重试 3 次。
- 升级失败（或中途取消）也会把独立适配器速率**切回原值**，不会把它留在 500 kbit/s。

## 部署到网站服务器

站点根目录就是 `tools/rmc/web/`，纯静态：

```bash
rsync -a --delete tools/rmc/web/ user@server:/var/www/rmc-web/
```

- **Nginx 样例**：[deploy/nginx.conf](deploy/nginx.conf)（HTTP→HTTPS、`.mjs` 的 MIME、gzip、缓存）。
  **必须 HTTPS**，否则浏览器不给 WebSerial 权限。
- **Docker**（本机或已有 TLS 反代后面）：
  ```bash
  cd tools/rmc/web
  docker build -t rmc-web -f deploy/Dockerfile .
  docker run --rm -p 8080:80 rmc-web        # http://localhost:8080
  # 或：cd deploy && docker compose up -d
  ```
- `.mjs`/`.js` 必须是 `text/javascript`/`application/javascript`，否则 ES module 被拒。
- 页面没有任何凭证；串口权限完全由浏览器的用户手势 + 站点权限控制。谁能打开页面，
  谁就能控制接在他自己电脑上的总线（站点本身不接触硬件）。要限制访问在反向代理层加认证即可。

## 真机排障（2026-12-10 实测结论）

用一台 `VID_16D0&PID_117E` 的 canable2 适配器 + 控制器（节点 1）实测，踩到两个坑，
现在的实现已经兼容，但换适配器/固件时要记得：

1. **各家 SLCAN 固件对"命令应答"的做法不一致。**
   本工程固件（`Core/Src/slcan.c`）对 `V/S/Y/M/A/O/C` 都回一个 `\r`；而
   **canable2-fw 只对 `V` 回一行 git 横幅**（`fbe82a6-dirty https://…/canable2-fw.git`，
   不是 `V1.0.0`），`S8`/`O`/`C` **一个字节都不回**。
   所以 `slcan.js` 把所有命令都按"可选应答"处理：收到 `BEL` 一定报错（速率/协议不匹配），
   没收到就继续；连通性由**描述符下载**来证明。日志里会打印实际拿到的横幅，方便判断是哪块板子。
2. **被中断的描述符下载会让固件继续往后推流。**
   固件 `cb_desc_active` 只有在 `offset >= len` 或新请求到来时才清；主机中途断开后，
   它每毫秒继续往 USB 推剩下的帧（最多把 TX 环塞满）。所以网页端发新请求前会**清收件箱**，
   并且**只接受形如 `[00 00][len u32 LE][crc u16 LE]` 的元数据帧**，把旧流的残留帧丢掉。
3. **描述符是一串连续的帧**（27 KB ≈ 4.6 k 帧，2 帧/ms）。一帧一注册等待器会在
   "等第一帧 → 注册下一个"的空窗里把同一个串口块里的后续帧全丢掉，所以
   `bus.js` 用**收件箱**（未匹配的帧先存着，`waitFor` 先查收件箱）。

真机自检（不需要浏览器，也不改设备状态）：

```bash
node tools/rmc/web/tests/real_device_smoke.mjs COM7
# 打开 → 描述符 → device.info() → 把 config.i_max 写回原值 → 监听 2 s 统计节点/心跳
# RAW=1 环境变量可打印原始帧
```

上面这台设备的期望输出：`311 个 endpoint，CRC 0xE883`、`fw 1.1.6.0`、`hw 4.2.98`、
`config.i_max 12 → 写回 12`、`节点 1：20 帧，心跳 state=1`。

单测写路径（打印收发帧，判断是帧格式还是 ACK 丢了）：

```bash
node tools/rmc/web/tests/write_probe.mjs COM7 config.input_mode 3
# 正常（当前分支固件）：
#   [tx] 0x108407f8 mt0x21 254->1   [00 00 b6 04 03 00 00 00]
#   [rx] 0x1087f804 mt0x21 1->254   [00 00 b6 00 00 00 00 00]   ← ACK 正确
#   [rx] 写 3：ACK 到了 / 读回 = 3
# 旧固件（2026-12-12 之前的镜像）：
#   [rx] 0x1087f960 mt0x21 88->254  [00 00 01 b6 00 00 22 b6]   ← src/载荷都错
#   写 3 失败：… 写没有应答（verify=false 时），但“读回 = 3”说明写入生效
```

只想看配置时可以：

```bash
node tools/rmc/web/tests/probe_config.mjs COM7   # 只读，打印运动相关配置
node tools/rmc/web/tests/csp_probe.mjs COM7 0.05 10 2   # ⚠ 会动电机：+0.05 圈、10 RPM、2 A
```

## 参数元数据（中文说明）

设备描述符必须是纯 ASCII（JointSDK 解析器不支持 `\uXXXX`），所以 `params.json` 里的中文
`brief`/`require` 单独生成一份：

```bash
make web-meta          # -> tools/rmc/web/data/params_meta.json
make check             # 校验它是否最新（改了 params.json 必须重新生成）
```

缺这个文件页面也能用，只是没有中文说明和"前置条件"提示。

## 测试

```bash
cd tools/rmc/web && node --test     # 或 make hosttest-web
```

零依赖（Node 18+ 的 `node:test`）：

- `crc16` / 29-bit ID / SLCAN 行编解码 / 参数类型编解码（与 Python `rmc` 的固定向量比对）；
- 描述符分片（正常 / 重复帧 / 丢帧重试 / CRC / **整块突发投递**）、`>4` 字节读写分段、写后读回；
- 总线事务队列：并发读不串台、超时、seq 迟到应答、收件箱；
- 假设备端到端（描述符→读写→动作→备份/恢复→扫描→运动）；
- OTA：`.bin`/`.hex` 解析、页计算与范围拒绝、对假 bootloader 的完整升级与校验失败路径、变砖恢复；
- 直连 USB-CDC OTA：掉线后同一个 SerialPort 重开（前几次 open 失败重试）、GO 后串口断开容忍、
  独立适配器超时仍报错；Chrome 重枚举时旧句柄永远失败 → 必须改从 `getPorts()` 取新句柄；
- WebSerial 胶水层（内存流模拟）：`V/S8/O` 握手、`T` 帧收发、BEL、断线、FD 的 `Y` 命令、
  **只回 V 的适配器也能打开**；
- 表盘纯数学：范围归一化、角度、量程取整、位置多圈折算（`tests/gauges.test.mjs`）；
- 运动语义：软限位 0/0 时 `loadRanges()` 报告"不限位"，配了限位时按实测报告；
  **运行中改目标立即生效**（`startLoop` 收函数）、模式↔输入整形配套规则、闭环反馈判定；
- MIT `0x00` 编解码与 Python 固定向量一致、NaN 拒绝、线上量程回退，以及假设备 MIT 往返；
- GR/量程读回前的心跳缓存会被清理（防止位置/目标被放大 `GR` 倍，例如 0.221 圈误成 1.9894 圈）；
- MIT 16 位位置会饱和到 ±12.5 rad；解码器用 `posClipped` 标出边界像素，
  `setMeasuredPosition()` 的 300 ms 新鲜无饱和位置覆盖它，过期不得拿饱和边界当实测；
- MIT 位置目标超 `posMax` 必须拒绝；`isMitPositionInRange()` 边界与心跳位置饱和标记有覆盖；
- 前端源文件必须是合法 UTF-8（防止批量文本替换把中文写坏）。

真机验收（维护者台架）：先 `node tools/rmc/web/tests/real_device_smoke.mjs COMx` 打通传输，
`node tools/rmc/web/tests/csv_live_probe.mjs COMx` 验"转着改目标"（使能 → CSV 20 RPM →
改 -20 RPM → 停止失能），再在网页里读参数树 → 改一个参数并保存 → 监视页曲线 →
使能后点动几度、CSP 小目标 → 急停 → 分别用独立 CANable 和新 OpenBootloader 的控制器
USB-CDC SLCAN 做一次等价于 `rmc flash` 的网页升级并核对版本。

## 目录

```
index.html / app.css / serve.py / package.json
js/core/    crc, cb(协议常量/编解码), slcan_codec, slcan(WebSerial), bus(事务队列+收件箱),
            endpoint(描述符/读写/动作), device, scan, motion, quick(校准/保存/重启的判定),
            ota, mock(假设备)
js/ui/      motion(控制台左), gauges(Canvas 表盘), monitor(控制台右), tree(参数+备份),
            backup, firmware, chart, dom
js/state.js js/main.js
data/params_meta.json         # make web-meta 生成
deploy/     nginx.conf / nginx-docker.conf / Dockerfile / docker-compose.yml
tests/      *.test.mjs（node:test）+ bridge.py / real_device_smoke.mjs / csv_live_probe.mjs /
            write_probe.mjs / probe_config.mjs / csp_probe.mjs```

## 排障

| 现象 | 原因 / 处理 |
| --- | --- |
| 点「连接」没反应 / 提示不支持 | 不是 Chrome/Edge，或页面不是 https/localhost（`127.0.0.1` 也算安全上下文）；按钮只支持 CANable / SLCAN 适配器 |
| 写参数报「写没有应答（长度/分段不匹配，或总线丢帧）」 | 2026-12-12 台架复盘：**旧固件**的 PARAM_WRITE 应答帧本身是坏的（ID `src` 变成 88、载荷多一个字节；`rmc` 的 Python 实现同样报错），写入其实已经生效。刷成当前分支固件后 ACK 恢复正确（`0x1087F804 1->254 [00 00 b6 00 00 00 00 00]`）。脚本仍然只等 400 ms 的 ACK、**以读回值为准**并提示一次，所以两种固件都能用。诊断：`node tools/rmc/web/tests/write_probe.mjs COMx config.input_mode 3` |
| 以前会报「SLCAN 命令 S8 没有回应」 | 已修：canable2-fw 只回 `V` 的横幅，`S/O/C` 无应答，现在按可选应答处理 |
| 速率填错报了 BEL，改对速率还是连不上 | 已修：`open()` 失败会释放串口/reader/writer，可以直接重连（以前要拔线或刷新页面） |
| 顶栏「急停」之后电机还在按旧目标跑 | 已修：全局急停先 `stopLoop()` 再广播 `0xC0`；设备离开闭环 >2.5 s 也会自动停发 |
| `O` 被 BEL | 页面速率 ≠ `config.can_baud`，或 `config.can_prot` 不是 1（CYBERBEAST） |
| 打开成功但描述符请求超时 | 节点号不对（先扫描）、接线/120 Ω 终端、速率不匹配、`config.can_prot` 不是 1；若 `config.usb_proto=0`（native）这个 CDC 口根本不是 SLCAN |
| 刚中断过一次下载，之后一直读不到描述符 | 固件会继续推旧流，页面已按"只认元数据帧 + 清收件箱"处理；仍失败时把适配器拔插一次再连 |
| 打开页面一片空白、控制台报模块 MIME | 服务器把 `.js/.mjs` 发成了 `text/plain`（Windows 注册表常见）；用 `serve.py` 或按 `deploy/nginx.conf` 配 MIME |
| CSP 一运行就朝奇怪的方向跑 | 位置是**绝对**的，原点由 `action.zero` 决定；先点「把目标设为当前位置」或点动按钮，别直接填 0 |
| 实时参数改了没反应 | 那些端点没有 `require`，改完立即生效；若显示 `EP_ERR_STATE`/错误，读 `<端点>` 确认当前值；`config.gr`/`kt` 这类要求门极关闭 |
| 升级中途串口消失 | 旧 OpenBootloader 的 bootloader 没有 CDC，直连请用独立适配器/先用 `rmc flash` 更新 bootloader；新 bootloader 会自动等重枚举（最多 8 s），Chrome 需通过 `getPorts()` 换新 `SerialPort` 句柄（0.6.0 的 `slcan.js` 已处理）；若仍失败看 USB 驱动/是否真为新 bootloader |
| 急停后不能动 | `FAULT_ESTOP` 是锁存故障：先清故障/复位，再使能 |
| 静止时速度读数抖 | 正常：那是编码器量化 + 固件测速窗口；用监视页看 `telemetry.velocity` 的统计而不是单点 |
