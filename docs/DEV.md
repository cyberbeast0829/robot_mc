# 开发者手册

面向修改固件的人。用户侧用法见 [USER.md](USER.md)。

当前代码、`params.json`、`tools/gen_endpoints.py` 及生成文件（`docs/parameters.md`、
`Core/{Inc,Src}/endpoint_defs.*`、`prefs_defs.*`）是参数名、默认值、限幅和线格式的
权威来源；本文只记录代码本身看不出来的设计理由、跨模块契约、安全规则和兼容性约束。
字段表、默认值表、测试清单和台架历史数据不再在此重复。

目录：[架构与不变式](#架构与不变式) · [标定](#标定) ·
[齿轮式双编](#齿轮式双编断电记忆输出轴位置) ·
[保护与限幅](#保护与限幅) · [电流环增益](#电流环增益k--ki-由标定的-rl-推导) ·
[电流环带宽的实测](#电流环带宽的实测scope--toolsiloop_bwpy) ·
[死区补偿](#死区补偿configdt_comp--configdt_comp_tol) · [MTPA](#mtpa每安培最大转矩) ·
[中断预算](#中断预算40-khz--6000-拍与它的优化顺序) ·
[速度环与位置环](#速度环与位置环csv--csp) · [齿槽转矩补偿](#齿槽转矩补偿anti-cogging) ·
[endpoint 协议](#endpoint-协议) · [params.json 与代码生成](#paramsjson-与代码生成) ·
[配置持久化](#配置持久化) · [Flash 布局与 OTA 契约](#flash-布局与-ota-契约) ·
[CAN](#can协议选择与-cyberbeast) · [测试](#测试) · [发布检查表](#发布检查表) ·
[接口变更规则](#接口变更规则)

## 架构与不变式

N32H473CE，Cortex-M4F，裸机。控制环 **40 kHz**（`DT = 25 µs`），由
`ATIM1_UP_IRQHandler`（优先级 0）驱动；ATIM1 update 同时硬件触发三路注入 ADC，
采样点在 PWM 峰值、低侧采样窗口内。

控制 ISR 顺序（`Core/Src/n32h47x_48x_it.c`）：

```
ps_start_read() → IWDG_ReloadKey() → analog_sample() → check_faults() → ps_finish_sample() → run_fsm() → can_tx_rx()
```

`ps_start_read()` 先发起编码器 SPI+DMA 读；`analog_sample()` 取三相电流；
`check_faults()` 在采样结果收尾之前执行；`ps_finish_sample()` 收尾编码器并更新
速度/PLL；之后才是状态机和 CAN 收发。主循环跑 `run_fsm_slow()`（保护巡检、配置
保存等慢任务）。

传输/参数层：USB CDC、vendor interface、CAN SDO/描述符最终都进入
`endpoint_handler(id, op, in, out)`；生成的 handler 直接读写 `params.json` 定义的
C 变量。当前文件结构见 `Core/Src` 与各头文件。

必须保持：

- **ISR 不 printf、不写 flash、不阻塞**（唯一例外：编码器 SPI+DMA 读，
  `ps_start_read()`/`ps_finish_sample()`）。
- **handler 只读写变量/置标志**，因为生成 handler 会在控制/CAN 中断上下文被调用。
- **动作端点（线上 `"type":"function"`）读和写都会触发**，与 ODrive 一致（其 endpoint
  协议没有读写位）。`require` 只是状态前置条件，不是读写判别：`action.idle_mode` /
  `action.clear_fault` / `action.reboot` / `action.reset_timing` 连 `require` 都没有，
  一次读就会停机/复位；遍历参数的上位机必须跳过 `function` 类型。标量端点必须由
  传输层显式给出读/写意图，不能从“payload 为空”推断。
- **`save_preferences()` 只在主循环、门极关闭时调用**；内部关中断覆盖整个擦写序列
  （N32 的 64-bit 编程在两次写之间被中断会死锁）。
- **IWDG 由控制 ISR kick**；不要制造 > 4 s 的停顿。
- **配置页只由 `preference_writer.c` 访问**。
- **参数表只改 `params.json`**，不手改 `endpoint_defs.*` / `prefs_defs.*`。

加一个参数：`params.json` 加条目（要持久化再加 `persist: true` + `default`）→
`make endpoints` → `make check` → `make` → `make hosttest`。

### 三相低边采样的重建（低边窗口不足的那一相）

三路注入 ADC 在 PWM 峰值采样，此刻三相低边同时导通；低边分流只在“这一相低边
导通窗口”有效。PWM1 下 CHx 在 `CNT < CCR` 期间有效、低边互补，峰值处窗口为
`AR - CCR`。本机 `INVERT_DTC = 1` ⇒ `CCR = AR*(1-dtc)`，窗口正比于 `dtc`：
min-max 注入把某一相顶到母线正端，**`dtc` 最小的那一相**低边几乎不导通，其分流
读数不可信，用另外两相重建（`i_x = -i_y - i_z`）。注意与 ODrive 的 PWM mode 2
相反：这里是 **CCR 最大**的那相低边窗口最小，不是 CCR 最小。

- 纯数学和 host 回归在 `Core/Inc/phase_current_law.h` /
  `tools/test_phase_current.c`：`pcl_low_side_ticks()`、`pcl_worst_phase()`、
  `pcl_reconstruct()`；三相都高于 `I_SAMPLE_MIN_LOW_FRAC * AR` 就不重建。
- 调用点在 `analog_sample()`，**在 `check_faults()` 之前**，所以过流判据看到的是
  重建后的三相。CCDAT 读到的是本拍已生效的值（上一拍 `set_dtc()` 写入、本次 UEV
  装入），本拍 `set_dtc()` 尚未执行。
- 判断放在 `PHASE_ORDER` 交换之前、用物理相序（`i_a/i_b/i_c` ↔ 三桥臂），中断内
  没有相序分支；`controller.i_min_low_ticks` 在 `init_controller_params()` 按 AR
  换算一次，中断里不做浮点除法/换算。
- ⚠ `DTC_MAX = 0.9` 满调制时最底相 `dtc` 只剩约 0.017，判据必然介入。`0.9` 是
  SVPWM 线性极限留余量的结果，**不要往 1.0 推**；min-max 注入保证同一时刻最多
  一相贴近底部。改 `DTC_MAX`/`DTC_MIN` 必须同时检查 `V_PER_CMD`（标定与母线功率
  估算共用）和这条判据。调试字段 `controller.i_recon` / `i_recon_count` 没有
  endpoint，台架用调试器读 RAM。

## 标定

`CALIBRATION_MODE` 的 ISR 链路是 `order_phases()` → `calibrate_encoder()` →
`measure_lr()`（`Core/Src/calibration.c`），全程在 40 kHz 控制中断里，**不能
printf**；阶段进度用 `cal_msg_push()` 交给主循环 `cal_print_flush()`。三段都完成
后由 `run_fsm_slow()` 退出到菜单并保存。

标定跑在控制中断里，主循环照常处理 CAN/USB，所以“标定时上位机连不稳”通常是
**描述符 CRC 变化导致的会话过期**（`EP_ERR_VERSION`），不是标定挡了主循环。

`order_phases()` 用“电压矢量转 `CAL_ORDER_CYCLES` 个电周期 ÷ 机械行程”求极对数。
行程**不在斜坡两端取**，而是在匀速段取两个采样点（斜坡的
`CAL_ORDER_FRAC_LO`/`CAL_ORDER_FRAC_HI`）相减并按 0.7 外推：同步旋转时负载角
恒定，差分中抵消。不要在斜坡结束瞬间取角度（读到动态负载角，极对数会被舍入
错）或保持末相位后比较静止点（静摩擦让转子停在离平衡点 `T_fric/k_spring` 处，
极对数随机算错，LUT 随之全错，现象是“标定完电机不出力矩”）。改这里必须连跑
几轮标定确认极对数稳定、LUT 幅值回到正常量级。

`measure_lr()` 是 ODrive 电阻/电感/Ld-Lq/磁链测量流程的 C 移植，关键约束：

- **两类电压上限分开**：`CAL_V_MAX` 是电感测量的翻转幅值（决定纹波与分辨率）；
  `CAL_LOCK_V_MAX` 是 R 积分器和 Ld/Lq 锁转子的直流钳位。用小钳位会让高阻电机
  永远到不了测试电流，R/Ld/Lq 阶段不收敛。
- **R 用实测的两步电流/电压** `(V2-V1)/(I2-I1)`，死区项相消；高阻电机第二步即使
  被钳位，只要两步电流差足够大结果仍成立。`CAL_KI_R`/`CAL_KI_LOCK` 用比 ODrive
  更大的值，否则高阻电机在测量窗口内稳定不到目标电流。
- **电感公式必须用 `|ΔI|` 幅值**：PWM 比较值预装载、ADC 采样对应两拍前写入的占空
  比，有符号累加会得到负增量。`cal_ripple_inductance()` 不要改回有符号形式，也
  不要在分子加 `R·I` 项（Ld/Lq 锁转子的直流压降已被 lock 电压抵消，剩余是二阶
  小量）。
- 测试电流 = `min(config.i_cal, config.i_max)`；过流保护照常在 `check_faults()` 生效。
- 任何一段失败都置 `comm_encoder_cal.failed`，回菜单且**不写 flash**，已有参数保持
  不变。阶段有依赖：`measure_lr()` 必须排在 `order_phases()` 之后（磁链公式要用
  刚测出的 R、L 和极对数）。
- **电压单位换算**：控制环 dq 电压不是物理伏特。`svm()` 的归一化由
  `hw_config.h` 的 `V_PER_CMD`（以及 `calibration.c` 的 `CAL_V_PER_CMD` 别名）
  统一；`measure_lr()` 在计算 R/L/λ 前乘该因子，落盘都是 SI 值。**改 `svm()`、
  `DTC_MAX`/`DTC_MIN` 或 `OVERMODULATION` 时必须一起改它**，否则 R/L/Kt 会按
  比例失准（母线功率估算也用它）。

结果写 `R_PHASE` / `L_D` / `L_Q` / `KT`（都持久化）；`telemetry.flux_linkage` 与
`telemetry.ld_lq_diff` 由这些值派生。

### `config.pre_calibrated`（进电机模式的前置条件）

- `run_fsm_slow()` 在三段全部完成后置 `PRE_CALIBRATED = 1` 再存盘；进入
  `CALIBRATION_MODE` 时立刻清 0（中途失败回菜单时“已标定”不再成立）。
  `action.reset_config` 走 `config_apply_defaults()` 也会清 0。
- 门禁三层缺一不可：`action.motor_mode` / `action.measure_inertia` /
  `action.tune_gains` 的 `require` 返回 `EP_ERR_STATE`；`cb_start_motor()` 直接
  忽略；`run_fsm()` 对所有入口（含串口菜单）兜底并置 `state.motor_refused`。
- 只能在门极关闭时写（`require: "!controller.gate_drive_enabled"`），避免运行中
  把当前控制依赖的标定数据注销。

## 齿轮式双编（断电记忆输出轴位置）

单圈绝对编码器只记得单圈内角度；齿轮式双编在转子齿轮旁啮合一颗齿数不同的
齿轮和第二颗绝对编码器，两路单圈读数合起来解出**转子在第几圈**，断电再上电后
输出轴位置（`telemetry.position`）无需回零即可接上。

- 纯数学在 `Core/Inc/dual_gear.h`，硬件侧在 `Core/Src/position_sensor.c`
  （`ps_sec_read()` / `ps_dual_gear_*()`），host 回归 `tools/test_dual_gear.c`
  覆盖 k=±1、k=3、镜像、噪声、窗口边缘。
- **原理**：设 f/s 为两路单圈归一化读数，则韦尼尔相位
  `Δ = (s − f) mod 1 = frac(k·θ/T2 + const)`，`k = T1 − T2`。Δ 每转子一圈只变
  `|k|/T2`，两次读数的 Δ 之差给出整圈数；单圈内小数仍用主编码器自己的计数
  （韦尼尔只负责“第几圈”）。
- **读数方向**：副编码器随正转变小时 Δ 斜率为 `−(T1+T2)/T2`，无歧义窗口缩到
  `±T2/(2(T1+T2))`。此时必须置 `config.gear_sec_reversed = true`，固件做
  `SEC_ENC_CPR − raw` 镜像，斜率恢复，窗口也恢复；不要把方向解释成
  `k = T1+T2`。
- **量程/约束**：无歧义窗口是 **±T2/(2|T1−T2|) 转子圈**，断电期间转子移动超过
  它就差整整一个相位周期 `T2/|T1−T2|`。齿数要接近但不等；`gcd(|k|, T2)` 是否
  为 1 不影响本模块的最近候选解码，按真实物理齿数填写即可。这个窗口就是断电
  记忆量程：本机 GR=9、30/27 给 ±4.5 转子圈 = ±0.5 输出圈；超出后差整圈/
  整相位周期属于设计限制，不是 bug。
- **参考**：Δ 的绝对值含安装位置常数，所以用“当前这一刻”定义参考：
  `gear_zero_phase` = 当前 Δ，`gear_zero_count` = 当前
  `turns·ENC_CPR + count_wrapped`，`gear_ref_valid = 1`。上电算的是相对参考的
  圈数差，常数项自动消掉。
  - 标定开始探测副编码器（`ps_sec_probe()` 连读两帧）；标定收尾在转子静止、
    门极关闭时顺带 capture，结果和标定数据一起存盘。capture 失败**保留旧参考**
    （参考是相位+计数成对的）。单独重取用 `action.gear_capture` + `action.save`；
    更换齿轮/编码器安装位置后必须重新 capture。
  - **标定不需要转电机**：参考就是把当前位姿定义成零差。上电恢复
    （`ps_dual_gear_restore()`，在 `TIM_ConfigInt` 使能之前调用）读副编码器、
    解出整圈数、置 `abs_turns_valid`，由下一帧 `ps_finish_sample()` 覆盖 `turns`
    并填速度历史；不要在恢复路径里直接改 `turns`，否则首帧逻辑会清零并产生
    假速度尖峰。`gear_ref_valid = 0`（默认）时行为与无副编码器相同。
  - 副编码器与主编码器同一 SPI1+DMA2，只 NSS 独立；**不进 40 kHz 中断**
    （上电/标定入口/收尾/诊断各一次），读取时关控制中断并有界等待；`0x0000`/
    `0xFFFF` 视为无应答，错误只累加 `telemetry.sec_enc_lost_frames`，不卡启动。
- **和机械零点的耦合**：`count_wrapped = (count − M_ZERO) mod CPR` 既定义主编码器
  单圈零点，也是参考的计数坐标系。改 `M_ZERO` 必须走 `ps_set_m_zero()`
  （`action.zero` 与 `config.m_zero` 写入口都走它）：它一起换 `turns`、
  `count_wrapped`、`old_angle`，并把参考按坐标平移。
  - 不要只改 `M_ZERO` 不换 `turns`（清零后读数会留在整圈上）；`old_angle` 不同步
    会让下一帧 rollover 检测多算一圈。整个切换关控制中断并重新播种速度历史。
  - ⚠ **不要在 `ps_set_m_zero()` 里顺手重取双编参考**：清零这一刻转子未必静止，
    参考重取必须由 `action.gear_capture` 在静止、门极关闭时显式触发。
  - 清零后记忆窗口不再以零点为中心；需要居中时再跑一次 `gear_capture`。
  - **`action.zero` 会立即写 flash**（含 `gear_zero_*` 和当时的
    `i_max`/`accel_limit`），台架脚本必须先恢复临时限流再调用。
- 参数/动作/遥测清单由 `params.json` 生成（`config.gear_*`、
  `action.gear_capture`/`gear_read`、`system.gear_status`、`telemetry.sec_enc_*`）。
  台架验收用 `tools/gear_test.py`（`check`/`verify`/`powercycle`/`ratio`/`capture`/
  `zero`，带临时限流恢复与超判据退出码）；用法以脚本帮助为准。整圈级偏差先查
  齿数/方向/参考，半圈/比例错通常是齿数或 `gear_sec_reversed` 配错。

## 保护与限幅

几类限制都由 `config.*` 控制；当前默认值见 `params.json` 与 `prefs_defs.c`：
出厂 OV 67 V、温度保护开启、`torque_lim` 3.0 N·m；UV、母线电流软限幅、过载热
模型默认关闭。不要在这里维护另一份默认值表。

- **OV 在任何状态都检查**：门极关断时母线也可能被外部推高。**UV 只在门极使能时
  检查**（USB 单独供电 `v_bus = 0` 时否则一上电就锁故障）并去抖。
- **`i_dc_max` 是估算母线的软限幅，只压不抬、不锁故障**：没有直流分流器，估算
  值不足以当保护。`torque_lim` 是输出端 N·m，换算后并入电流上限，与
  `command.t_ff`/`telemetry.torque` 同量纲。
- 温度保护在 `[lo, hi]` 间线性降流，超过 `hi + 5 °C` 锁故障（避免阈值抖动）。
- 新增故障位 `FAULT_UV` / `FAULT_FET_OT` / `FAULT_MOT_OT`；CYBERBEAST 把 UV/OV
  都映射为 `CB_ERR_VOLTAGE`，过温归 `CB_ERR_MULTIPLE`（精确原因读
  `telemetry.fault` 或查询错误）。

### NTC 温度（照搬 ODrive）

- 系数和分压网络来自 ODrive 板；CBL89 若不同会造成系统性偏差，**上台架先用
  室温核对**，偏差大就改两组系数。换算结构不变。
- ⚠ **Horner 系数顺序是 ODrive 约定：`c[0]` 是最高次幂**；反过来乘不会编译
  报错，但室温下 MOS/电机温度会离谱地偏大/偏负。
- 两级一阶低通在主循环更新，`dt` 由 `controller.loop_count` 差算出（主循环
  没有固定周期，打印/擦 flash 都会拉长一拍，固定 dt 会让滤波时间常数漂移）。
- 换算有 `isfinite` 保护（异常写 0 并清状态），避免 NaN 留在状态/比较里。
- 温度只上报和保护，不参与电流环；`telemetry.temperature` 当前等于 MOS 温度
  （旧的温度观测器函数体已注释掉）。

### 母线电流 / 功率估算

没有直流分流器，`commutate()` 用上一拍 dq 量反推母线电流和机械功率；
`V_PER_CMD` 唯一定义在 `hw_config.h`（母线功率估算与标定共用）。误差在一个
控制周期内，**对监控与软限幅够用，不能当保护**；`0x44` 母线电流与 `0x47` 电/
机械功率同为估算值。

### 堵转 / 卡死保护（`FAULT_STALL`）

`FAULT_POS` 只覆盖 CSP 且只在位置环未饱和时判定，漏掉“位置环顶在 `v_max` 上
被堵住”和 CSV/MIT 没有“该动没动”判据的缺口。堵转保护补这两块。

- 判据在 `Core/Inc/stall_law.h`（host 测 `tools/test_stall_law.c`）：参考速度
  与实际速度误差持续超过门限、且电流高于 `stall_i_frac · i_ref`；电流用 dq
  幅值 `sqrt(i_d_filt²+i_q_filt²)`，因为 MTPA/弱磁会把电流分到 Id。`i_ref` 不含
  温度降流，降流本身不会被当成堵转。连续 `stall_time_ms` 满足锁
  `FAULT_STALL`，下一拍 FSM 关栅。
- 检测在 `run_fsm_slow()`（主循环 ~1 kHz），**不进 40 kHz 中断**，不新增滤波器，
  不改变环路相位/带宽；`dt` 用 `loop_count` 差并钳位，和 NTC 同一做法。
- **布防条件**（`stall.c:stall_armed`）：使能、已标定、`MOTOR_MODE`、门极使能；
  以下强制复位：`pos_hold`（界外冻结不算跟随失败）、惯量/齿槽标定、`scope`
  注入、离开电机模式/命令清零。
- 误报与限制：重力保持/MIT `v_des=0` 不布防；**TORQUE/CURRENT 帧每帧把
  `v_des=0`**，所以即使开 `stall_impedance_en` 也覆盖不到——纯力矩下“顶满不动”
  与重力保持物理上无法区分，只能靠 `torque_lim` 或 I²t 过载。低速/静摩擦/dither
  不足 0.85×上限，不会误报；`accel_limit` 大于电机能力是物理真的推不动，先核对
  斜坡；`|I|` 来自已有调试滤波，不进入控制路径。
- 诊断/上报：`telemetry.stall_timer` / `stall_flags`（G1/G2/G3）、`FAULT_STALL`
  位；CYBERBEAST 归 `CB_ERR_CONTROLLER` 并在心跳/查询错误带出。台架脚本
  `tools/stall_test.py`（退出时回菜单并恢复参数）。

### 过载保护（I²t 热模型，`FAULT_OVERLOAD`）

瞬时过流（`1.5×I_MAX`）与 NTC 之间有一段盲区：持续高于绕组连续额定又低于瞬时
跳闸的电流，只有分钟级 NTC 或没有 NTC 的电机就完全没有绕组保护。本功能用一阶
热模型补这一段。纯数学在 `Core/Inc/overload_law.h`（host 测
`tools/test_overload_law.c`），主循环在 `Core/Src/overload.c`：

```
τ·dq/dt = I² − q,   h = q/I_c²,   I_c = config.overload_current
```

`I_c` 是稳态达到额定温升的电流，`h ≥ overload_warn` 预警，`h ≥ 1` 锁
`FAULT_OVERLOAD`；冷态恒流跳闸时间 `t = τ·ln(S/(S−1))`，`S=(I/I_c)²`，热态由
q 自动处理。**不要退回纯 `∫(I²−I_c²)dt` 累加器**：它在 `I=I_c` 时不冷却、停机
后要另定义衰减，热态/冷态曲线不自然；一阶模型自带指数冷却，只有一个时间常数。

- **电流信号 `|I|` 是峰值相电流幅值**（与 `i_max`/`telemetry.i_q` 同量纲）：
  数据手册的 RMS 连续电流要 `×√2 × (0.8~1.0)` 才能填进 `overload_current`，
  直接填 RMS 会让跳闸点低 √2 倍。38 Hz 滤波去掉 PWM 纹波，不进入控制路径。
- 积分在 `run_fsm_slow()` 里按控制拍数节流到约 1 kHz（总开关关着也继续冷却，
  重新打开时热状态真实）；**跳闸只在 `gate_drive_enabled` 时锁存**。q 离开
  电机模式、`zero_commands()`、`reset_foc()`、清故障**都不复位**；上电 q=0。
  ⚠ 清故障后 h 仍 ≥1 时再次进电机模式会立刻再跳，先等 `telemetry.overload_h`
  降下来。
- **fold-back 可选**：`overload_foldback > 0` 时，h 从 `overload_warn` 到 1 把
  电流上限从 `controller.i_lim_base`（温度/转矩限幅后的标称上限，`commutate()`
  每拍在热 fold-back 之前写入）线性压到 `overload_foldback·I_c`。**不能用
  `i_max` 做插值起点**——它已含上一拍 fold-back，会形成逐拍收缩的棘轮。默认
  关闭，避免机器人关节静默掉力；只改电流上限权限，不改变环路增益。
- 遥测 `overload_state`/`overload_h`/`overload_cap`：只要配了
  `overload_current` 就报告真实热状态，关总开关只抑制 WARN/FOLD/TRIP 动作。
- 整定：先按峰值口径确定 `I_c`，再选 τ（数据手册或由 NTC 拟合，绕组 τ 通常小于
  机壳），先只开 `overload_enable` 观察 WARN 与 `overload_h` 余量，台架用小
  `I_c`/τ 验证跳闸时间，确认后再开 fold-back。重力保持大电流零速是真实发热，
  不是误报；高速铁损/纹波不在模型里，NTC 仍是兜底；热状态断电重启按冷态处理。
- 上报：`FAULT_OVERLOAD` 与其他故障一致，回菜单/`action.idle_mode` 清除；WARN
  上升沿打印一次；CYBERBEAST 归 `CB_ERR_MULTIPLE`，心跳 MOTOR 位，不新增帧。

## 电流环增益（k / ki 由标定的 R/L 推导）

`current_loop_retune()`（`foc.c`）按标定出的 `config.r_phase` / `l_d` / `l_q` 做
极点对消，把 `config.i_bw` 变成真正的穿越频率：`k` 正比于 L、`ki` 只取决于
R/L，两者都是电机参数。**不要把 K_SCALE/KI_D 写死为唯一来源**：同一组常数
换一台电机穿越频率会差几个数量级。未标定或 R/L 无效时退回 `hw_config.h` 的
常量兜底；推导出的 `k` 钳在 `I_LOOP_K_MAX`（防止 L 被写成量级错误时增益失控）；
`i_bw` 本身由 `config_apply_limits()` 钳位（上限供台架扫极限，生产建议用更低
带宽）。离散化和两拍延迟使实际穿越低于 `i_bw`，带宽越高相位裕度越低；
**`i_bw` 现场不要为了“更冲”推到上限**，台架扫极限时必须听噪声并确认无故障。

调用时机：上电初始化（prefs 载入后）、每次进 `MOTOR_MODE` 的 `reset_foc()`、
标定收尾（R/L 写出后立即重算并打印一行核对值）、写 `config.i_bw` 的 endpoint
`set`（不需要重启）。台架验收只看只读的 `telemetry.current_k_d/k_q/ki_*` 是否
与当前 R/L 一致，以及扫 `i_bw` 后的噪声/故障。

## 电流环带宽的实测（`scope.*` / `tools/iloop_bw.py`）

靠 endpoint 轮询测不了电流环：一次 CAN SDO/USB 往返 0.3–1 ms，有效采样只有
100–300 Hz。所以测量做进固件（`Core/Src/scope.c`）：

- **中断侧**：`scope_apply()` 在 `field_weaken()` 之后、`commutate()` 之前改写
  被测轴的 `i_d_des`/`i_q_des`（另一轴为 0，齿槽/弱磁不参与）；`scope_capture()`
  在 `commutate()` 之后取同一拍 `i_d/i_q/v_d/v_q`。阶跃和正弦都只做采样与
  相关累加（`sincos_lut` 查表，无 libm）；`atan2/log`、结果合并都在主循环
  `scope_poll()`。中断里绝不做除法/超越函数。
- **解调与判据**：闭环 `T = scope_fb_amp/scope_cmd_amp ∠scope_phase`，用
  `L = T/(1−T)` 反算开环，再用 `scope_law.h` 的 `sl_margins()` 读穿越/PM/GM
  （host 测 `tools/test_scope_law.c`）。**相位必须先解卷绕**；相邻频点相位变化
  必须 < 180°，工具超限会告警。`telemetry.scope_state == 3` 表示结果已由主循环
  算完，不要由中断直接置 3（否则主机可能读到未算结果）。
- **约束**：上限由“PM 余量/延迟”决定，实测等效延迟使带宽有物理上限，再加 k
  只是贴着失稳；幅值不能太小，低电流有死区畸变（死区补偿打开后低偏置也能测，
  但仍建议从 amp≥0.5 A、bias≈1.5 A 的 d 轴起步，参考被 `i_max` 削掉时
  `scope_clip` 置 1，该点作废）。`scope_motion` 是捕获窗内转子电角度行程，
  q 轴注入必须很小；齿隙大的关节锁不住就改用 d 轴。`scope_noise` 是去直流/
  基波残差 RMS，某频点突然变大则该点不可信。增益裕度读 `—` 通常是因为单积分器
  + 延迟在测量范围内到不了 −180°。安全：只在门极使能时注入，离开电机模式立即
  中止，另有 2 s 硬超时。
- **中断开销**：`scope` 空闲几乎无开销，正弦测量期间会让部分拍超出 6000 周期
  （偶发丢拍是基线中断本来就近满预算的既有问题）；改动 scope 后按中断预算判据
  复测。
- 用法以 `python tools/iloop_bw.py --help`（`bode`/`sweep`/`step`）为准；
  `--port` 是开发板 USB CDC，SLCAN 适配器是另一个串口。`scope.wave` 的 passive
  模式（3）用于速度纹波，主循环卡住判据要按 `scope.decim` 放大。

### 死区补偿（`config.dt_comp` / `config.dt_comp_tol`）

半桥死区 + 器件正向压降使实际相电压总比指令低，方向与相电流相反。电流环只能
抑制基波：小电流/过零附近 `Kp*err` 抵不过恒定损失，必须等积分器累积——这是
“低力矩时电流环迟钝”的原因，**与 `i_bw` 无关**。算法在 `Core/Inc/dtc_comp.h`，
唯一调用点在 `commutate()` 的 `svm()` 之后、`set_dtc()` 之前：

```
dtc_x += frac * clamp(i_x/tol, −1, +1)      // 逐桥臂，x=u/v/w ↔ i_a/i_b/i_c
```

- **逐桥臂而不是折算成 alpha-beta 矢量**：死区误差本来就是逐桥臂的；Clarke
  投影会把三路 ±Ve 压成平面矢量、丢共模并在调制限幅附近先被钳位。逐桥臂还能
  按腿门控。
- **不需要知道 GHS/GLS 与 CHx/CHxN 的对应，也不需要知道分流放大极性**：死区
  误差总是减小电流幅值，补偿方向就是“让 i 变大”，而“dtc 变大 ⇒ i 变大”由
  电流环正增益保证。方向搞反台架一测就露。
- `frac` 是**占空比当量** `Ve/v_bus`（死区是被吃掉的时间，与母线电压无关），
  中断里不读 `v_bus`、不做除法；硬件死区对应 `tim.c` 的 `DeadTime`，器件压降由
  `frac` 的取值吸收（出厂默认 0.008 为本板实测合计当量）。平滑符号
  `clamp(i/tol)`：硬 sign 会在过零来回跳；`1/tol` 只在参数变化时算一次。
- 输出钳位到 `[DTC_MIN, DTC_MAX]`，NaN 落到 `DTC_MIN`（本拍不补）。**补偿后的
  `dtc` 合法区间是不变量**：`set_dtc()` 的 `pcl_check_needed` 判据用的就是补偿
  后的值。
- 只作用在闭环路径：标定走 `commutate_open_loop()`，要干净的电压阶跃，**不补**。

**`dt_comp_tol` 必须大于采样时刻的电流纹波摆幅**：符号取自每拍一次采样，纹波
峰峰值可能数安。`tol` 太小时近零电流段靠每拍翻转的符号决定方向，补偿本身变成
扰动源（残差暴涨、偶发大超调）；`tol` 太大则平滑区铺到正常工作电流，补偿被线性
稀释。ODrive 的默认值对应另一台机器的纹波，不能照抄。换母线电压/电感后要重选。
根治方向（给符号加平均滤波或改用 `i_d_filt/i_q_filt`）会引入相位滞后并要重新
验证反向行为，属独立改动。

**不要往上加**：`config.dt_comp` 有参数上限（当前 0.012），实测最优在 0.008
附近。超过真值后多出的补偿等于在回路里塞负电阻，零电流附近自激、残差暴涨；
这也意味着**不要再叠加独立的死区/静摩擦前馈**（重复补偿就是过补偿）。按
V0≈0 标定而不是凭手感加；V0 的静态折算系数随转子电角度变化，但补偿零点与该
系数无关，所以“把静态 V0 压到 0”是稳定判据。换功率板/FET 后按
`tools/iloop_bw.py step` 的 V/I 拟合重新标定 `frac` 并写进 `params.json` 默认值；
这不是制造公差敏感的常数。

**作用域是“力矩带宽”和电压域模型精度，不是低速运动的平滑度**：实测死区对速度
环（远低于电流环带宽）的相位影响很小，0.05 rad/s 阶跃/保持/匀速的差异落在
减速箱粘滞/背隙的重复性以内。别指望用补偿消除摩擦感；低速纹波要动机械或调
`vel_integrator_gain`。中断开销相对于基线有少量增加，改完要复测 `timing.overrun`
与分段最大值。

文献与开源实现调研（含外部版本快照）单独保存在
[research/deadtime_compensation.md](research/deadtime_compensation.md)。

## MTPA（每安培最大转矩）

凸极电机（`Ld < Lq`）的 d 轴电流也产生磁阻转矩；同样转矩下把一部分电流挪到
负 d 轴可减小总电流。`config.enable_mtpa` 打开后，`mtpa_apply()` 把控制律输出的
“转矩当量 q 电流”拆成 `(Id, Iq)` 再交给电流环。**转矩指令本身不变**。纯数学在
`Core/Inc/mtpa_law.h`（host 测 `tools/test_mtpa.c`），插入点在所有转矩来源汇总
之后、弱磁之前（`motion_control → motion_dither → cogging_apply → mtpa_apply →
field_weaken → scope_apply → commutate`），弱磁要在 MTPA 的 Id 上继续加深而不是
覆盖。

### 公式与求解约束

```
τ = 1.5·p·(λ·Iq + ΔL·Id·Iq),  ΔL = Ld − Lq < 0
MTPA 条件：Iq² = Id² + k·|Id|,  k = λ/|ΔL|
y·(k + √(k² + 4y²)) = 2·k·a      （a = |iq_cmd|，Newton 求 y=Iq）
```

电流圆上的最优点用于判断饱和。⚠ **不要退回 ODrive 4680 的“轨迹 + 一次代入”**：
固定点迭代在强凸极（ξ 到 3）会震荡，转矩可超出指令很多；Newton 与凸极强度
无关，迭代上限见 `ml_mtpa_newton` 处常量与测试。⚠ **小电流必须用有理化形式**：
`(−λ + √(λ²+q²))` 在 `q ≪ λ` 时灾难性抵消，float32 下极小的 `Iq` 会让 Id 直接
归零（应有 Id∝Iq²）。头文件里两处除法都已有理化，不要改回。

### 与其他控制律的关系

- **弱磁**：两个 Id 都 ≤0，取更深的那个、**不叠加**；Id 变了按保转矩公式重算
  Iq，再按电流圆收口。惯量/齿槽标定期间 `mtpa_on()` 返回 0，整条路径走原来的
  线性 KT 关系。
- **转矩限幅**：`config.torque_lim` 用上一拍 `kt_eff` 换算（本拍 Id 还没定）。
  `kt_eff = KT + 1.5·p·ΔL·Id` 有 5% KT 下限兜底。遥测/机械功率/老协议转矩一律
  用 `controller.kt_eff`；MTPA 关且 Id=0 时逐位不变。
- **求解必须在主循环：中断里只查表**。第一版在 40 kHz 中断里直接 Newton，取指
  等待（flash 等待+ICACHE 未命中约 2.7 拍/指令）让 ISR 超预算。现在
  `mtpa_service()` 在参数（KT/极对数/L_D/L_Q/I_MAX/mtpa_id_frac 等）变化时重建
  一张小表，双缓冲 + `mtpa_tab_gen` 发布，中断里的 `mtpa_apply()` 只做一次
  乘法+取整+两次线性插值。**不要把求解内联回中断**；表分辨率由
  `tools/test_mtpa.c` 的 `test_table_resolution` 守着。
- **峰值转矩口径**：`i_q_des` 是 SPM 等价电流，MTPA 还能多给 `g` 倍转矩，所以
  电流上限在这套口径里要乘 `g`：`commutate()` 每拍把实际电流上限换算成
  `controller.i_q_peak = mtpa_iq_peak(i_max)` 并更新 `mtpa_scale_f`；
  `torque_control()` 钳在 `±i_q_peak`；CSV/CSP 用 `mtpa_iq_scale()` 再用
  `i_q_peak` 兜住（帧内 cur_limit 按 I_MAX 钳过）。速度环/位置环增益不需要重算：
  `i_q_des` 到转矩仍是严格的 `KT·GR`。
- **两个容易写错的地方**：
  1. **`torque_lim` 要除 `cosφ = |i_q|/|I|`，不能只除 `kt_eff`**：转矩由 i_q
     产生，限幅限的是 |I|；只按 `TORQUE_LIM/(kt_eff·GR)` 换算会少交付转矩。
     MTPA 关时 cosφ=1，与改动前逐位一致；T=0 时整块跳过。
  2. **饱和点必须按实际电流圆收口，不能按 `I_MAX`**：温度降流/转矩限幅会让
     `i_max` 远小于 I_MAX；若仍用大圆比例取 Id，小圆上 Iq 被 `√(i_max²−Id²)`
     卡住，强凸极降流时 MTPA 会比不开更差。`mtpa_iq_peak()` 用实际 `i_max`，
     `mtpa_apply()` 先把指令幅值钳到它。`test_live_limit` 守着“|I|=live”和
     “不劣于 SPM”两条。
- 先读 `telemetry.mtpa_gain`（电流极限处的转矩增益）判断是否值得开，不要凭经验
  或只看凸极比开；`enable_mtpa` 默认关闭。台架验证时用参考侧 `kt_eff·i_q_des`
  作判据，自由关节上测量转矩会随运动漂。新增/改参数后的 OTA 闭环照发布检查表
  执行；不要为了这个功能增加 CAN 帧/字段。

## 中断预算（40 kHz = 6000 拍）与它的优化顺序

`timing.*` 报的是 DWT 周期数（240 MHz，1 拍约 4.17 ns）。实测主要成本不是跨
TU 调用，而是 **flash 等待 + ICACHE 未命中（约 2.7 拍/指令）** 和少量硬件等待。
因此优化方向是保持 flash 预取缓冲与 ICACHE 同时打开、减少指令数，而不是把
函数搬进 SRAM。

- **`.ramfunc` 是负收益，不要再做**：试过把控制 ISR 全链路搬进 SRAM，只有 FSM
  段略好，菜单/ADC/编码器/CAN 段和总时间全面变差（240 MHz 下 SRAM 取指也要
  等，且与中断里的大量 SRAM 数据访问争用总线）。真要重测注意 RAM 代码段与
  ZI/栈同区、flash→RAM 调用有 veneer。
- **双更新截止时间**：前提不是 `total_max ≤ 3000`，而是**从进入中断到
  `set_dtc()` 写 `CCDATx` ≤ 12.5 µs**（谷值 UEV 要装载）。`can_tx_rx()` 必须
  排在 `set_dtc()` 之后，CAN 的尖峰才落在截止时间之外；不要把 `set_dtc()` 后移。
- CAN 慢帧（SDO 读写/描述符请求）已入队到主循环执行；重排前先测同负载下的
  `seg_can_max`。慢帧队列和控制帧之间必须保持“控制帧到达先排空队列”，见 CAN
  一节。
- 改动前后读 `timing.overrun`（必须 0）、`timing.period_max`（< 0.6×
  `timing.isr_period`）、`timing.seg_fsm_max`（对比速度/位置环 1/1 与默认分频）。
  用 `action.reset_timing` 清零。

## 速度环与位置环（CSV / CSP）

三条环都跑在控制中断里、相位锁在 PWM 更新上：电流环固定 40 kHz；速度环按
`config.vel_loop_prescaler` 分频；位置环再按 `config.pos_loop_prescaler` 分频。
`motion_control()` 按 `controller.ctrl_mode` 分发：阻抗（MIT/旧协议/力矩/电流
及 `command.mode=0`）直接走 `torque_control()`；速度（CSV/`command.mode=1`）
速度 PI → `i_q`；位置（CSP/`command.mode=2`）位置 P → 速度指令 → 速度 PI →
`i_q`。纯数学在 `Core/Inc/motion_law.h`，host 测 `tools/test_motion_law.c`。

- 分频默认值见 `params.json`；**两个环必须留在控制 ISR**（放主循环会让外环带宽
  掉到 10 Hz 量级）。速度环不要低于约 1 kHz，`MOTION_PRESCALER_MAX` 是硬上限。
  把两个分频都设 1 可作为“带宽上限”对照，用来区分限制来自增益还是采样。
- **位置软限位**：`config.p_min`/`p_max` 是**设定值**软限位，允许目标区间不是固定
  `[P_MIN,P_MAX]`，而是“界内 + 一条通向当前位置的走廊”（界外只允许朝界内的目标，
  允许回转、不允许继续超限）。判据在 `ml_pos_cmd_range()`/`ml_pos_cmd_clamp()`，
  通信层写 `p_des` 和控制层每拍 CSP 都钳：位置在动，写入口那一刻的界会过时，所以
  不能只钳一次。`P_MAX <= P_MIN` 时软限位完全不限（区间 ±FLT_MAX），但 MIT 的
  位置位域仍有自己的 ±12.5 rad 量程，不要把两者混为一谈。
- **方向闸** `ml_pos_dir_gate()` 覆盖 CSV/CSP 速度指令（在斜坡之后、速度 PI 之前
  就地写回，否则限位解除时会从旧设定值冲出）和阻抗/力矩/电流的 `i_q_des`（在
  `torque_control()` 之后、镜像到 `i_q_ref` 之前）。用实测位置、无滞环；只丢越界
  方向的那一拍，指令本身不改；被闸后的值体现在 `telemetry.v_setpoint`/
  `telemetry.i_q_des`。`cogging_apply()` 在闸之后叠加，弱磁只会减小 |i_q|，不能
  把越界方向的力矩重新放大。
- **CSP 界外冻结**（`controller.pos_hold`）：切到位置模式时若实测位置已在限位外，
  `p_des` 可能是陈旧值，追它会把关节强行拉回界内。`motion_seed()` 在切换拍置
  `pos_hold`：不追 `p_des`、不跑输入整形、`v_target=0`（原地保持），不参与
  `FAULT_POS`。解除条件：主站写入不同的 `p_des`（比较冻结快照），或关节回到
  界内；解除时清轨迹/滤波状态从当前位置重新起步；`zero_commands()` 清 `pos_hold`。
  例外：切换时 `p_des` 本身也在界外（明确往回收的目标）则直接跟踪、不冻结；
  界外重复写同一个值不算新目标。
- **外环不损失电流环带宽**：外环只产生 `i_q_des`，`commutate()` 的增益/采样/
  `svm()` 预装载顺序未改；外环在更新拍才执行，分频后绝大多数拍不跑。可用带宽
  由**速度估计**决定而不是控制频率，降外环频率换不到电流环好处。⚠
  **`i_q_des` 必须每拍从 `controller.i_q_ref` 重新赋值**：`field_weaken()` 是
  就地累加 `i_q_des`，分频等待期间若沿用旧值，弱磁会逐拍叠加。
- **单位**：外环全部是输出轴量，输出是电机端安培；参数单位见 `params.json`
  的 `unit` 字段和 `docs/parameters.md`。**抗饱和**：速度 PI 饱和时积分乘 0.99
  衰减（与 ODrive 同款），位置环无积分器，位置误差通过 `v_limit` 转成按速度
  上限追赶。
- **输入整形**（`config.input_mode`）：只整形喂给控制环的设定值，不选择控制环
  （那是 `command.mode`）。模式编号与 ODrive 一致：0 保持、1 直通、2 速度斜坡、
  3 二阶位置跟踪滤波、5 梯形位置规划、6 力矩斜坡、10 加加速度受限 S 曲线；
  4/7/8 不支持按直通，9（MIT）等同直通。3/5/10 是轨迹发生器，在位置环频率产生
  位置/速度设定值，轨迹速度**取代**帧间差分前馈（不要叠加 `pos_ff`），也不再
  叠加 `accel_limit` 的斜率限制。模式切换/进出电机模式时 `motion_seed()` 清
  滤波/规划状态并从**实测位置**起步。规划函数保持 `noinline`（`ML_PLAN_FN`），
  不要重新内联进 `motion_control`（会把寄存器/代码体积带进每个 40 kHz 中断）。
  CANopen CSP 按协议强制 `PASSTHROUGH`、由主站每拍给点，不受 `input_mode` 影响。
- 轨迹/斜坡限值：`vel_ramp_rate` 非 0 时同时作为加速与减速速率（对称）；为 0
  时用 `config.accel_limit`/`decel_limit`。`trap_*` 为 0 时按回退链沿用
  `v_max`/`accel_limit`/`decel_limit`；`trap_vel_limit` 只能比运行期限速更紧
  （始终取 min），否则会出现轨迹与位置环限速矛盾而必然触发 `FAULT_POS`。
  位置环输出速度夹取与轨迹巡航速度是两回事。参数每拍读取，改完立即生效。
- **速度限制开关**：`config.enable_vel_limit` 关闭后 CSV/CSP 与 CYBERBEAST 不再
  压 `v_max`，`command.v_des` 的描述符范围也随之放开（否则“关掉限速”仍写不进
  去）。`enable_torque_vel_lim` 在阻抗/力矩/电流模式也限速，按 ODrive `limitVel()`
  的安培域形式：`i_q = clamp(i_q, (v_max−v)·vel_gain, (−v_max−v)·vel_gain)`；
  高速时把推力压向刹车侧，超过 `v_max` 不再有超速方向余量。

### 多圈位置：整数绝对位置 + 滑动局部坐标系（2026-12 修复）

**绝对位置只允许用整数计数。** `EncoderStruct.count_multi` 是 `int64`
（`turns * ENC_CPR + count_wrapped`），覆盖整个 int32 `turns` 范围，旧的
`int32 count_multi` 在 ±32768 电机圈会回绕。`angle_multiturn` 是历史 float
遥测字段（`2π·count/CPR`）：256 圈后尾数开始丢计数，15000 圈时步长约 81 个
count，**禁止**它再进入位置环、阻抗、软限位、状态位或标定；`tools/test_position_law.c`
把这个边界和 `count_multi` 的 int64 范围都固定成回归。

**控制层用局部坐标系。** `controller.pos_origin_counts` 是 int64 整数原点，
`pos_origin_out_rad` 是它的输出轴绝对 rad（double 换算，GR/单位换算也用 double）。
`motion_control()` 每拍调用 `motion_frame_sync()`：转子离原点超过
`POS_FRAME_MAX_TURNS = 32` 圈时，原点跟到当前计数，并把所有局部位置状态一起
平移（`pos_trap`、`pos_scurve`、`pos_filter`、`pos_hold_des`、`inertia_pos_start`；
速度/加速度/时间不变）。因此局部位置和局部目标始终只有几十圈量级，float 分辨率
≤ 0.5 个编码器计数，和累计圈数无关。协议层的 `controller.p_des` 仍保持“绝对输出轴
rad”语义；控制用 `p_des_local`（float 协议）或精确 `p_target_counts` +
`p_target_from_counts`（CANopen CSP/PP）得到局部目标。停止/故障/重新使能时
`zero_commands()` 使局部坐标系失效，下一次 `motion_control()` 按当前位置重建。

**误差、限位和上报。** `position_law.h` 提供纯函数：先做 int64 计数差，再乘
`2π/(CPR·GR)` 转 float；软限位的动态走廊规则用 `pl_pos_cmd_clamp_counts()` 在
计数域实现。CI402 的 CSP/PP 目标（含 0x60B0 offset/相对 PP）、0x607D/config
限位、0x6067 到位窗口、0x6062/0x6064/0x60F4 都用计数域计算和用户单位 double
换算；CSP 帧间前馈用相邻目标计数差，不再对两个巨大绝对 float 做减法。
`motion_law.h` 的规划器有 `ml_*_translate()`，原点平移时状态连续；`TRAP_TRAJ`
从上一拍实际规划输出续接（原实现把 `p_des` 当起点，目标变化时 `dx=0` 会直接
跳到目标）。

**其他位置消费者。** 标定、齿槽标定和惯量标定各自在动作开始捕获一个局部原点
（`CalStruct/CoggingCalStruct.pos_origin_counts`），只用计数差的小角度；齿槽的
`start_abs` 也改成 int64，表索引计算不再在 ±32768 圈溢出。`foc.c` 的
`torque_control()` 用 `p_des_local - theta_mech_local`；`theta_mech` 绝对 float
只保留给遥测。

**协议边界（未变，但不能混为一谈）。** CANopen 的 0x607A 是 int32 输出轴用户
单位，修好后主站目标/反馈都能到 1 个用户单位（默认 1/65536 输出圈）；CYBERBEAST
CSP 的线上目标是 float32 输出 deg，MIT 的 `p_des` 是 16 位定标（默认 ±12.5 rad
输出），累计几千圈后主站侧本身无法表达细的绝对目标。固件内部精度已经与圈数
无关，但这两条 float 协议的绝对坐标限制需要协议层局部坐标/精确帧或回零才能
消除，不能靠内部 float 修复。

### 自适应窗口最小二乘测速（取代外环 PLL）

运行期速度反馈不用 PLL，而是 `position_sensor.c` 的
`ps_update_velocity()`（纯数学 `motion_law.h`）：按控制周期累加单圈计数块，对最近
若干块的位置做最小二乘，斜率即速度。

- 计数不动则斜率精确为 0（PLL 做不到）；窗口越长噪声越低但滞后越大。
  窗口长度按速度和**指令值**自适应（`ml_ls_window()`）；用指令值是为了破除
  “静止时窗口最长 → 增益被压低 → 推不动电机 → 测速恒 0 → 窗口缩不回”的死循环。
  增量维护需要三角权重（拟合位置不是增量），**必须 int64 累加**，且
  `ml_ls_slope()` 里不能做整数除法（会丢半 count）。
- 两套窗口：`comm_encoder.velocity`（参数 `config.vel_est_noise`）给遥测/标定/
  测量；`velocity_fast`（参数 `config.vel_ctrl_noise`）给速度环与位置环。
  **MIT 阻尼与 `enable_torque_vel_lim` 不用它**：`commutate()` 的 `dtheta_mech`
  仍是 `velocity_diff` 整数差分，因为最小二乘窗口静止时最长，起步几十毫秒的
  阻尼反馈会被读成 0；`inertia_step()` 也用 `pll_velocity`（阈值/台阶按 PLL
  噪声标定）。PLL 保留但只用于齿槽标定的内环（离线动作、噪声被分箱平均，需要
  低滞后；用最小二乘窗口会导致标定内环跟不上斜坡、两遍对不上）。
- 增益调度：`motion.c` 按 `ml_lag_gain_scale()` 随窗口滞后同比例压低 kp/ki，
  零点位置不变；高速时系数接近 1，低速时环路变慢靠前馈维持。默认
  `vel_ctrl_noise` 已是 0.02，**不要为了更平滑继续往下调**（窗口变长→滞后被
  增益调度压掉→扰动抑制变差）。
- 摩擦前馈（`fric_coulomb`/`fric_viscous`/`fric_eps`，由 `ml_friction_ff()`）只在
  CSV/CSP 生效；别取得比实际摩擦大（过补偿本身会成为极限环）。`dither_amp`/
  `dither_freq`/`dither_v_max` 在 q 轴叠加高频小正弦打破 Stribeck 负阻尼；
  1 RPM 台架默认档位有效，过大/过频反而更差；静止不注入，只在 CSV/CSP 生效。

### 中高速纹波的来源

300~600 RPM 的 1× 转频纹波幅值**正比于转速**，不是转矩扰动该有的 ∝1/ω 形状，
更可能来自编码器/换向角度误差；与齿槽补偿、速度环增益关系不大，台架还有固定
的机械/联轴器共振峰。先用 `tools/vel_ripple.py` 的角度域残差比较 `raw` 与
`count(LUT)`：若中高速 LUT 反而更差，说明编码器线性化表当前是净负贡献；改进
方向是编码器线性化/分辨率，而不是继续加大齿槽表或降低 `vel_ctrl_noise`。报速度
纹波数字时必须写明测量窗口（`vel_ripple.py` 的拟合窗口决定带宽），不同窗口可差
数倍。

### 编码器速度 PLL（仅齿槽标定内环在用）

`ps_update_pll()` 在**单圈计数**上做临界阻尼 PLL（与 ODrive `Encoder::update()`
一致），输出 `comm_encoder.pll_velocity`。用单圈计数是为了避免多圈浮点位置超过
2^24 后丢整数分辨率；丢帧时不预测；首样本直接对齐、不追赶（半圈相位差会产生
几十 rad/s 的速度尖峰，进电流环就是冲车）。**运行期遥测与逻辑都用最小二乘
速度**；不要因为“噪声大”把 PLL 带宽压到影响相位裕度，也不要重新把 PLL 接回
外环。`pll_bandwidth` 的当前默认值与噪声/相位权衡以 `params.json` 和台架记录
为准；带宽越高相位滞后越小、静止噪声越大，带宽过低会在 `vel_gain` 较高时失稳。

### 惯量标定与增益推荐值

`action.tune_gains` 按标定出的 `config.inertia`、`config.omega_c`、
`config.tune_margin` 计算并**只写 RAM**（不落盘，验证满意后再 `action.save`），
要求菜单态且 `KT>0`、`GR>0`。公式按惯量/转矩常数/减速比推导，见
`motion_law.h`；当前默认参数见 `params.json`（`tune_margin` 默认是 0.94）。
计算得到的只是起点：

- 积分增益和位置增益的比例（`ω_c/25` 类、`pos_gain = ω_c/30`）是台架试出来的，
  不是教科书串级设计值；`vel_integrator_gain` 用 `ω_c/5` 会 stick-slip 极限环，
  `pos_gain` 取 `ω_c/5` 会严重过冲。改用这些比值前先复测。
- **位置环过冲主要来自 `accel_limit` 太小，而不是相位裕度**：加速度限得太慢时
  位置一直追、速度上不去，追上后速度还没降下来就过冲。CSP 想要快，先放开
  `accel_limit`，不要靠加 `pos_gain`。
- `tune_margin` 补线性公式对摩擦的忽略，只放大速度环；它**跟着惯量测量值和
  关节摩擦走**，换一次惯量标定就要重扫一次 margin，不要跨关节照搬。最终值以
  `csv --sweep` 为准。
- **`action.measure_inertia`** 自动进出电机模式，每个动作连跑 3 轮取中位数（单轮
  受齿隙/摩擦影响离散大），全过程在控制 ISR 内、不 printf/写 flash。状态机用
  **两个同向电流台阶**而不是 ±对称法：模型 `J·a = KT·GR·i − c` 中重力+库仑摩擦
  的常数项在同向差分里抵消，±对称法会高估 J。单个台阶在位移/速度超限时提前
  结束；制动是主动刹车，避免有限位关节撞限位。**自动回菜单是必须的**：否则测完
  门极仍开、转矩为 0，重力负载会垮下来；回菜单后紧接 `action.save`（save 要求
  门极关闭）。
- 速度阈值按 PLL 噪声峰值设定并留余量，改编码器或大幅改带宽时要重新核。整个
  action 期间 `system.inertia_status` 运行中是 1，只有整个动作结束才发布最终
  结果（成功 2，否则最近失败码 >2）；失败时保留原 `config.inertia`。结果只写
  RAM。打断路径 `zero_commands()` 会把状态机复位成 IDLE 并置失败（否则下次进
  电机模式会从半个台阶续跑）；标定期间 `run_fsm` 跳过命令超时检查，且跳过
  `inertia_req` 待处理周期（避免请求在 `motion_control()` 采纳前被清零）。前提
  是 KT/GR 有效、关节能自由转一小段（3 轮净行程约 0.5 rad）、齿隙已消除。
- `omega_c` 的上限由延迟（电流环+速度估计+零阶保持+采样）决定而不是惯量；
  超过一定值就是在跟延迟赛跑。摩擦主导的关节线性公式会给小值，用 margin 补，
  再用 sweep 定最终值。旧台架的整定数值只作记录，不要当默认值。

### 位置跟随误差故障

`config.pos_error_fault > 0` 时，位置环在**未被 `v_limit` 饱和**的情况下
`|pos_err|` 连续超过阈值 100 ms 锁存 `FAULT_POS`，需显式回菜单清除。只用
“未饱和”是因为远目标追不上时误差大是正常的；**因此阈值必须小于 `v_max/pos_gain`**，
否则条件永不成立。固件在 `telemetry.pos_error_fault_suggest` 给出上限
`min(e_recover, e_limit)`（惯量未标定时只用 `e_limit`）；这是上限，行程小的关节
应取更小值。上报走 MIT 响应 `CB_ERR_CONTROLLER` 与 `QUERY_ERROR`。

### 台架脚本与整定步骤

`tools/csv_csp_test.py` 负责命令租约刷新（`command.*` 租约默认
`config.can_timeout=100 ms`，手动逐条敲命令维持不了，测出来的“环路不工作”
其实是保护动作）。它自带三重中止闸（故障、速度、位置误差超限，`--abort-vel`/
`--abort-pos-err` 可配，任一触发立即退出并在 finally 里 `action.idle_mode`
关门极）、`--min-bus` 防“主电源没上电”误判，**会真的转电机**；纯速度/位置环
没有行程保护（除非开 `pos_error_fault`），调试时手放急停上。子命令与参数以
`--help` 为准。

整定顺序：先 `plain` 看 MIT 基线 → `sweep` 扫 `vel_gain`（脚本临时把积分置 0
后恢复）→ 选定后加积分跑完整正反转 → 试 `pos_gain`（从较小值起，先放开
`accel_limit` 再考虑加增益）→ `action.measure_inertia` → `action.tune_gains` →
`csv`/`csp` 验证 → 满意再 `action.save`。判读基线：`err%` 大说明力矩不足或增益
不够；`overshoot%` 大或 `UNSTABLE` 是相位裕度不足（退到该增益的约 1/2.5）；
积分持续爬升查积分过强/机械卡住；`i_q_des` 顶限幅而速度不动查母线/`i_max`/
机械。标定/整定结果**都不会自动保存**。

## 齿槽转矩补偿（anti-cogging）

齿槽力矩随**转子机械位置**周期变化，低速表现为速度波动/爬行，位置保持表现为
周期误差。补偿是**前馈**：按转子位置查一张“所需 i_q”表加在 `i_q_des`。纯数学
在 `Core/Inc/cogging_law.h`（host 测 `tools/test_cogging.c`），状态机/前馈在
`Core/Src/cogging.c`。

- 表覆盖**一个转子机械周期**，量化格式见 `cogging.h`；索引用**编码器原始计数**
  `encoder->count`（线性化后、未减 `M_ZERO`），所以 `action.zero` 改机械零点不会
  让表失效；换编码器/重新标定编码器才会。按转子而不是输出轴是因为齿槽基波
  比输出轴快 GR 倍，按输出轴做表要么丢高次谐波要么表长乘 GR。点数由
  `COG_N` 决定，当前密度对 22~24 次谐波有足够采样；插值用 Catmull-Rom 三次，
  线性插值在每周期点数较少时会削幅值。存储是 `internal.cogging_lut` 的
  `hidden` blob（只进 TLV、不进描述符）；容量上限由 `prefs_codec.h` 的
  `PREFS_MAX_*` 和生成器检查，**不要在文档里复制这些数字**。
- **标定**（`action.cogging_calibrate`）：自动进 `MOTOR_MODE`，`cogging_cal_step()`
  接管控制（外环分频/整形/故障判定不参与），使用用户自己的外环增益，所以先
  `action.tune_gains`。默认 `COG_METHOD_SWEEP`：匀速正反转各扫一圈（约
  `2×cogging_sweep_ms`），按转子位置分箱累加速度环 P+I 输出，分箱前过两级
  90 Hz 低通（压低速度环振铃），换向过渡丢弃，两遍各自去均值+多项式去趋势
  后平均。匀速时是动摩擦（正反抵消），比逐点停住法的静摩擦污染小；`HOLD`
  方法保留但不推荐（慢且静摩擦污染大）。**两种方法都必须用
  `cog_bin_of_count()`/`start_bin` 这套绝对计数约定**（早期 hold 法用相对起点
  点号，导致整张表被随机旋转、补偿相位全错；host 测试守着这个回归）。
- **后处理**：每遍去均值+多项式去趋势，因为正反抵消不了重力，而重力在一个
  转子圈内是慢变趋势（`config.cogging_detrend` 可调阶数；直驱或无外载可调小）；
  两遍平均→坏点插值→再去趋势→量化。质检（坏点过多或两遍 RMS 差异过大）失败时
  **旧表保持但 `cogging_valid=0` 停用补偿**；成功只置 `cogging_valid`，
  **不自动保存、不自动打开 `cogging_en`**。
- 运行时：`fsm.c` 的 ISR 链里 `cogging_apply()` 紧跟 `motion_control()`、在
  `mtpa_apply()`/`field_weaken()` 之前：查表、乘 `cogging_gain`、钳
  `cogging_max` 加在 `i_q_des`；之后的限幅/弱磁仍按原顺序收尾，补偿不能绕过
  电流/电压限幅。标定期间不动作；`zero_commands()` 调 `cogging_abort()`，离开
  电机模式/故障/CAN 超时都会把标定停在 IDLE，不会下次续跑。
- 台架用 `tools/cogging_test.py`（`status`/`calibrate`/`dump`/`on`/`off`/`reset`）；
  判读看 `system.cogging_amp`、`cogging_mismatch` 与 dump 的谐波阶次（应落在
  极对数/槽数倍数上），**按阶次而不是总 RMS** 判断补偿效果；残余纹波多半来自
  速度估计/编码器而不是齿槽，不要靠加长表解决。未做谐波模式/在线 LMS（ISR
  代价高），需要时按接口变更规则另开。

## endpoint 协议

与 ODrive fibre v0.1 同构，CAN、CDC、SLCAN、vendor interface 共用同一份参数表和
`endpoint_handler()`；外层与 CRC/帧格式由 `Core/Src/endpoint*.c`、`slcan*.c`
实现，本文不复述线格式。出货板没有 USB 座，客户实际只走 CAN（`rmc` 默认 CAN）。

- CAN SDO 直接调 `endpoint_handler()`，不经过 `endpoint_process()`：没有描述符
  CRC 每次校验，也没有状态字节；只读端点、类型不符、`require` 不满足都会照常
  回写 ACK，**主站必须读回校验**。动作端点读也会执行（见架构不变式）。
- CDC 由持久化 `config.usb_proto` 在**开机时**选择（`system.usb_proto` 是实际
  值）：native 保留 ASCII 菜单 + `0xAA` endpoint + `myprintf`；SLCAN 默认下 CDC
  只跑 SLCAN，`myprintf`/菜单改走 USART3，vendor interface 仍可用。切换走
  `set config.usb_proto` → `action.save` → `action.reboot`（或 USART3 SETUP 的
  `u`）；`action.reset_config` 恢复默认。
- USB 是复合设备：一个 CDC + 一个 vendor interface；USB 中断（优先级低于控制
  ISR）只做 ≤64 B 拷贝并保持端点 NAK，CRC/描述符下载/handler/应答都在主循环，
  不阻塞 FOC；响应上限 63 B 避免短包歧义。Windows 上 vendor interface 需 Zadig
  装 WinUSB/libusb-win32（CDC 仍由 usbser 占用）。PMA 布局见 `usb_conf.h`。
- **不是 odrivetool 线上协议**：保留 `EP_REQ_WRITE`(bit14) 显式读写、响应多一个
  `status` 字节、endpoint 0 版本探测为 `[crc][len]`。标量端点严格区分读写；动作
  端点（线上 `function`）读写都执行以对齐 ODrive 语义，让 JointSDK 可直接用；
  上位机用 `rmc`。响应状态码见 `Core/Inc/endpoint.h`；描述符 CRC 不匹配返回
  `EP_ERR_VERSION`，长连接/GUI/JointSDK 会话**必须重连重下描述符**，`rmc` 每次
  启动会自动拉。请求一次只有一个未完成项；vendor 传输用 USB 流控，CDC 是字节流
  （`req_pending` 未清时新帧丢弃）。
- **SLCAN**：只在 `usb_proto_active()==SLCAN` 时工作。路由规则：主机→本节点单播
  只本地投递、不上总线；主机→本节点广播同时上总线；主机→其他节点上总线；总线
  RX 回显。控制器 TX 的回显判定用 CYBERBEAST 学到的 `slcan_host_id` 或 legacy
  的“本地注入期间 + `ID==CAN_MASTER`”。**在总线上没见过真主站时**，CYBERBEAST
  控制器 TX 只回显/丢弃，不上总线（单节点没有 ACK 不会把 TEC 顶到 bus-off）；
  `C` 关闭通道和 USB reset 清这个标记。见过真主站后，本地注入的 `Source` **不
  会**改写心跳/应答目的地；USB 主机与总线主站同时在线时，USB 主机要用同一个
  `Source` 才收得到自己的回显。位率只接受与 `config.can_baud`/`can_prot` 匹配的
  码；Classic 下 `Y` 不参与匹配（上位机常固定发 `Y2`/`Y5`）；`C` 清空本次
  `S`/`Y` 请求。SLCAN 模式放宽全局滤波、legacy 由软件过滤节点号；环形缓冲满会
  丢帧并计数。**进 OpenBootloader 后 App 的 USB 消失，但 OpenBootloader 自己会枚举
  一个 CDC-only 的 SLCAN 虚拟 CAN 端口（同一 COM 口，见下文 OTA 契约）**，所以 rmc
  仍可用 `--interface slcan --channel COMx flash ...`；没有跑新 bootloader 的旧板仍
  需外部 CANable 或总线上另一节点。SLCAN 编解码按 LAWICEL 公开命令集实现，不要
  拷贝 canable2-fw 的 GPL 代码。
- **rmc**：`tools/rmc/` 是独立可发布包，**PyPI 名 `robotmc`，命令/import 名
  `rmc`**；`tools/mc_ep.py` 是转发 shim（重新导出 `Device`/`EpError`/
  `TYPE_CODES`/`DEFAULT_*`），老脚本与 `make hosttest-py` 不用改。用法、协议
  选择、发布流程见 `tools/rmc/README.md` 与脚本帮助。
- **endpoint 0 描述符**：纯 ASCII JSON 数组，`tx_data` 偏移 `0xFFFFFFFF` 返回
  `[crc][len]`，其它偏移返回片段。修改 `descriptor_json()` 时不能破坏：不能出现
  `\uXXXX`（JointSDK 轻量解析器不支持）；类型名限生成器支持的集合；动作端点写
  `"type":"function"` + 空 `inputs`/`outputs`，**不能写 `void`**；总长 ≤ 65535。
  描述符变化 CRC 自动变，旧会话会收到 `EP_ERR_VERSION`。

### 动作端点与 ID 策略

`action.reboot` / `action.enter_dfu_mode` / `action.enter_bootloader_mode` /
`action.reset_config` 等 handler **只置 pending 标志**，真正动作在 `run_fsm_slow()`
执行；handler 里不能直接复位（应答发不出去）。

- 三条软复位路径（`reboot_pending` / `dfu_pending` / `bootloader_pending`）在
  `run_fsm_slow()` 里都先请求回 `MENU_MODE`、清 ATIM1 的 MOE 并把
  `controller.gate_drive_enabled` 置 0，然后调用 `gate_driver_pins_pull_low()`
  把六路预驱输入（GHS_U/V/W=PA8/PA9/PA10，GLS_U/V/W=PB13/PB14/PB15）切成
  GPIO 推挽输出并驱动为低，0.5 s 后才 `NVIC_SystemReset()`。**不能只靠复位前
  写 ODR**：复位会清掉 GPIO 配置，所以 DFU 的 `Jump_To_BOOT()` 在
  `SetSysClockToHSI()` 之后、跳转之前还会再调用一次该函数；OpenBootloader
  自己的 `GPIO_Init()` 也必须主动拉低这六脚，并兼容其它型号用作 GLS 输入的
  PA7/PB0/PB1（不能像旧代码那样把旧板宏 MUX1=PB15=GLS_W 当 GPIO 拉高；旧板
  MUX2/PC13 在 OpenBootloader 中也不再驱动）。
- `action.reboot`：走普通复位，**不动 `_reboot_cookie`**（正常启动它本来就是
  42，`!=42 → 再复位` 是启动状态保险）。未保存修改会丢。
- `action.enter_dfu_mode`：走 DFU 延迟复位路径，复位前把 `_reboot_cookie` 写成
  `0xDEADBEEF`，`early_start_checks()` 延时后 `Jump_To_BOOT()`；与菜单 `d`、
  legacy CAN 特殊命令 `0xFF` 同义（后两者也只在主循环置 `dfu_pending`，不在
  串口/控制 ISR 里直接复位），要求门极关闭。**装了 OpenBootloader 后这条在本板
  不可靠**（ROM ISP 起来后被上电复位弹回，DFU 设备不出现），所以刷机只把
  CAN OTA 当正式手段。
- `action.enter_bootloader_mode`：cookie 写成 `BOOTLOADER_MAGIC_VALUE`
  （`0xB00710AD`），`0x08000000` 的 OpenBootloader 停在升级模式（CAN Classic
  500 kbit/s、握手 ID `0x128`）；与菜单 `b` 同义，要求门极关闭。
- `action.reset_config`：`config_apply_defaults()` + `config_apply_limits()` +
  `save_preferences()`，**保存成功后自动重启**（CAN 参数是运行期读取的，改了不
  重启会让主站失联，且 `config.*` 与 `comm_encoder.*` 会混合）；要求门极关闭，
  flash 写失败时**不**重启。`action.erase_config` 擦两页并回读校验，成功后自动
  重启，之后 `prefs_loaded=0`、未知记录也消失。
- `system.save_status` 语义是“最近一次写 flash 的结果”；会更新它的路径有
  `action.save`、`action.zero`、`action.reset_config`、`action.erase_config`、
  标定完成、setup 退出。
- **ID 只增不改、永不复用**：改名 = 新 ID（旧 ID 留空号）；改单位/含义 = 新 ID +
  迁移。退役 ID（`action.encoder_mode`/`action.setup_mode` 等）在
  `tools/endpoint_ids.json` 里占位，**永远不要重新分配**；`action.enter_menu` →
  `action.idle_mode` 保留原 ID 是交付前唯一的一次性例外。**自 2026-12-10 起**，
  客户交付后的任何改名/语义变更都必须走新 ID 或 `PREFS_SCHEMA` 迁移；新增条目时
  `make endpoints` 自动分配注册表当前 `next_id`，不要手填“下一个数字”。
- `command.*`（含 `command.mode`）直接写 `controller` 字段、**不持久化**，描述符
  不给 min/max（`range_dynamic`：真实范围由固件宏/配置在运行期决定）。两条硬
  语义：**写入刷新命令租约**（否则 endpoint 写入的力矩活不过
  `config.can_timeout`，自动卸力失效保护被破坏；**不要**靠把 `can_timeout` 置 0
  绕过，那会被存进 flash）；**进入 `MOTOR_MODE` 先 `zero_commands()`**（否则
  空闲态设的 `t_ff` 会在门极打开第一拍生效）。

## params.json 与代码生成

`params.json`（仓库根）是唯一真源：endpoint、描述符、持久化表、默认值、限幅、
参数手册都由它生成。生成物提交进仓库（Keil 和没装 Python 的机器要能编译）。
生成器/生成文件职责、字段语义见 `tools/gen_endpoints.py` 与 `params.json` 自身，
不要在文档里再列字段表。

- ID 规则只增不改、永不复用（见上节）；生成器维护 `tools/endpoint_ids.json`
  永久注册表。
- 生成器校验：类型/access 合法、`void` 有 `call`、可读写端点有 `get`/`ref`、
  `persist` 有 `ref` 和 `default`、持久化容量限制（从 `prefs_codec.h` 的
  `PREFS_MAX_*` 读取，单条/总载荷/条数越界直接失败）、每个生成的 `case` 必须
  `return`。改 `call`/`set` 时不能 printf、写 flash、等 DMA；需要延后做的只置
  标志（`save_pending`/`zero_pending`/`request_fsm_state()` 带临界区），**不要从
  handler 直接调 `update_fsm()`**（那是串口输入路径）。
- 命令：`make endpoints` 重新生成；`make check` 校验生成物/文档是否最新；
  `make` 编译；`make hosttest` 跑主机测试。Windows 默认 `PYTHON=py -3`，其它
  平台 `python3`，可用 `make check PYTHON=...` 覆盖。

## 配置持久化

`prefs_codec.c` 是纯逻辑（可主机测试），`preference_writer.c` 管 flash。块格式
（头、记录、CRC、对齐）以 `prefs_codec.h`/`prefs_codec.c` 为准；本文只提醒设计
约束。

- **为什么不用裸数组**：旧格式是固定数组整块 + 版本相等判断，下标即语义，加/
  删/重排会错位，版本不等就整体丢弃。现在记录以 **endpoint ID** 为 key，与
  RAM 布局解耦；已删除参数的记录会作为未知记录原样透传，恢复同 ID 参数时能
  拿回旧值。
- **保存**：在开中断下序列化 TLV 并把旧块中当前固件不认识的记录追加；然后
  `__disable_irq()` 覆盖擦非活动页、按 double-word 编程（每块 kick IWDG）、校验
  magic/schema/CRC/序号；通过才切换 `active_sector`，失败保留旧页并返回 0。
  掉电最多丢“这一次保存”。关中断是必须的（N32 64-bit 编程死锁）。
- **加载**：`main.c` 顺序 `config_apply_defaults()` → `preference_writer_load()` →
  `config_apply_limits()`。两页都有效取序号大的；记录匹配要求 ID+type+len 全等
  （不会把 int32 memcpy 到 float）；缺记录保持默认值。
- **变更策略**：新增参数用默认值；删除参数保留未知记录透传；改名=新 ID（旧值
  留在旧 ID）；改单位/含义=新 ID+`PREFS_SCHEMA` 迁移；**不要**同 ID 改 C 类型/
  长度（会静默回默认值）；改块布局/编码必须 `PREFS_SCHEMA`+1。
- **迁移**：`prefs_block_valid()` 继续接受上一个 schema，`preference_writer_load()`
  用 `prefs_block_schema()` 辨认版本并就地做一次性换算，只在 RAM 里换算，下次
  保存自然写出新 schema；**不要在加载后顺手再存一次**（开机擦写 flash）。已有
  迁移：schema 1→2 把 `config.can_timeout` 从控制周期改成毫秒（40 周期=1 ms，
  四舍五入，0 仍关闭；新默认 100 ms）。
- 容量与 blob 尺寸的硬约束以 `prefs_codec.h` 的 `PREFS_MAX_*` 和
  `prefs_defs.c` 的 `_Static_assert` 为准；改 `params.json` 的 `size`/`N_LUT` 时
  两者一起改。`make hosttest` 覆盖往返、缺记录默认、未知记录透传、CRC/schema
  拒绝、别名拒绝、容量失败和迁移；改动编解码后必须跑。

## Flash 布局与 OTA 契约

**这是“OTA 后配置/标定还在”的唯一硬前提。**

| 区域 | 地址 | 大小 |
|---|---|---|
| OpenBootloader | `0x08000000` – `0x08007FFF` | 32 KB |
| App | `0x08008000` – `0x0807BFFF` | 464 KB |
| 配置页 A | `0x0807C000` – `0x0807DFFF` | 8 KB |
| 配置页 B | `0x0807E000` – `0x0807FFFF` | 8 KB |

- 链接器 `N32H473CE_FLASH.ld` 的 `ORIGIN=0x08008000, LENGTH=0x74000` 与
  `Keil/ODrive_N32.sct` 必须一致；向量表偏移 `VECT_TAB_OFFSET=0x8000` 必须跟着
  改。三处不一致的表现是“能启动、但所有中断按 bootloader 的向量表分发”。镜像
  超 app 区链接直接报错。
- **bootloader 契约**（独立仓库 OpenBootloader）：只擦/写
  `0x08008000..0x0807BFFF`，**禁止 mass erase**（会连 bootloader 和两个配置页
  一起清掉，之后必须重烧 bootloader）；不要把自己的参数放配置页；恢复出厂只擦
  app 区；**bootloader 必须喂 IWDG**（App 上电就启用 ~4 s IWDG，App 用 magic
  软复位进 bootloader 后它仍在计数，不喂狗升级到一半就复位，magic 丢失后跳回
  App，OTA 永远做不完；OpenBootloader 主循环和 CAN 收包等待里都调
  `OPENBL_IWDG_Refresh()`）。
- **进入/使用**：`action.enter_bootloader_mode` 或菜单 `b` 写
  `BOOTLOADER_MAGIC_VALUE` 到约定地址，bootloader 读到后永久停留升级模式；
  普通上电等约 200 ms 看 CAN `SYNC`（`0x128`/`0x7F`）后跳 App。`rmc flash` 内置
  整条流程（进入、SYNC、按镜像擦页、写、回读校验、GO、重连核对
  `prefs_loaded`）；低层 `tools/blcan.py` 仍可用，**`--erase auto` 只擦镜像页，
  不要用 `--erase mass`**。刚进 bootloader 后的第一个 erase 可能 ACK 超时，
  需要先重发 SYNC 再重试（`rmc flash`/`recover` 已自动化；手工操作先
  `blcan.py sync`）。
- **USB CDC-SLCAN 虚拟 CAN**（2026-12 起 bootloader）：bootloader 只枚举 CDC ACM（没有
  vendor interface），CDC 上跑 App 默认 `usb_proto=1` 的同一 SLCAN 命令集，但帧被直接
  喂给 OpenBootloader 自己的 CAN 命令层（虚拟 FDCAN 帧源，不经过 FDCAN2 外设，也无需
  CAN 总线 ACK）。`rmc --interface slcan --channel COMx flash <fw>` 可复用现有 CAN OTA
  流程；`rmc` 在 App 复位后会等待同一 COM 重新枚举并重试 SYNC。CDC 描述符沿用 App 的
  VID/PID、芯片 UID 序列号和 CDC interface 0/1，**Windows 实测仍复用同一 COM 口**
  （COM12，App→bootloader→App 全程）。bootloader 的 SLCAN 只接受 500 kbit/s（S6）和
  11 位标准 `t` 帧；冷启动的 USB 握手窗口约 1.5 s（`BOOT_USB_GRACE_MS`），主机打开
  COM（DTR）后则一直等待。**网页版**（`tools/rmc/web`）也按同一机制直连 OTA：进
  bootloader/GO 后 CDC 断线重枚举，经 `navigator.serial.getPorts()` 取同 VID/PID 的
  新 `SerialPort` 句柄重试重开（Chrome 的旧句柄会永久 `open()` 失败，最多等 8 s），
  GO 后的断开按已跳转处理；旧 bootloader 在 bootloader 阶段没有 CDC，网页/rmc
  直连仍需先换新 bootloader，或使用独立 CANable。调研与实现记录见
  `docs/research/usb_ota.md`，bootloader 侧说明见其 README。
- **OTA 闭环验证（发布前必做）**：记录 `config.gr`、`config.m_zero`、
  `system.prefs_sequence` 与某固定角度下的 `telemetry.encoder_raw` → 用客户同款
  流程做真实 OTA → 核对新版本、`system.prefs_loaded=true`、`gr/m_zero`、
  `prefs_sequence`、`encoder_raw` → `action.save` 后序号 +1、`save_status=1` →
  断电重启抽查。不符先查 bootloader 擦除范围。
- 失败恢复：保存掉电用另一页；擦写失败旧页保留；两页都坏回默认值 +
  `prefs_loaded=0`，需重新设置+标定。主动恢复出厂：`action.reset_config`（保存
  成功后自动重启，连标定一起清，CAN 回出厂默认）或 `action.erase_config`（擦两页
  并回读校验后自动重启，未知记录也消失）；两者都要求门极关闭。legacy 是
  `CAN_OP_CONTROL` 命令，CANopen 是 `0x1011:01="load"` / `0x2010:00="ERAS"`；
  后两者门极使能时静默忽略（SDO ACK 不带状态）。`rmc factory-reset`/`erase-config`
  封装了整条流程。
- **本地烧录**：别用 `JLink.exe loadfile` 或 UV4 默认设置直接烧（SWD 读回不稳，
  可能“看起来成功”实际跑旧镜像）。用 `tools/flash_jlink.py`（默认 250 kHz +
  分块写 + 逐块回读 + 重试 + 整片校验，`--erase` 会清配置页）。烧完核对
  `system.prefs_loaded`/`prefs_sequence`/`config.kt`，并做描述符自检（任意
  endpoint 能读回即闪存内容与镜像一致）。整片擦除后必须重新 `action.calibrate`
  再 `action.save`。

## 与 ODrive 端点的对照（缺什么、为什么）

本工程用扁平短名，ODrive 的根节点名挂在 `system.` 前缀下（`params.json` 要求
名字带点）；必要兼容字段通过 `system.*`/`telemetry.*` 提供。**刻意不提供**：
制动电阻相关（本硬件无制动电阻通路，`RM_EN` 在 CBL89 上是 `GLS_V`）、
`comm_intf_mux`（无可用接口复用开关，旧板宏在本板已是下管驱动）、
`enable_r120`（板上 120 Ω 终端不可控，没有 GPIO，给了端点只会“写了没效果”）。
其余映射以当前 `params.json` 为准；不要把完整映射表再抄回本文。

## CAN：协议选择与 CYBERBEAST

**三个持久化参数决定协议与物理层，开机时读取一次，写入后下次上电生效**：

- `config.can_prot`：旧 11-bit、CYBERBEAST、CANopen 三选一。
- `config.can_baud`：≤1M 是 Classic 位速率；>1M 表示 CAN FD（仲裁域固定 1M，
  数据域取该值，支持 2M/4M/5M）。
- `config.can_tdc`：FD 发送延迟补偿（数据域 tq），-1=自动（=数据域 tseg1，与
  ODrive/canable2-fw 一致）、0=关闭、>0 手动；只对 FD 生效。
- `config.can_hb_ms`：CYBERBEAST 心跳周期（0 关闭）。

`system.can_prot_active` / `system.can_fd` / `system.can_baud_active` 报告真正
在跑的值。`can_prot=0` 时 `can_baud>1M` 钳到 1M；FD 数据速率不在 2M/4M/5M 表里
时退回 Classic 1M 并如实置 `can_fd=0`，不做静默降级。Classic 速率必须能被
40 MHz 按 40 tq 取样点整除。**为什么必须开机生效**：NBTP/DBTP、消息 RAM 元素
大小（8 B vs 64 B）和滤波器类型都由这些值决定，运行期重建会打断 40 kHz 控制；
因此 `MX_CAN1_Init()` 从 SysInit 段移到配置加载之后。

- **5M 数据域必须开 TDC**：实测不开 TDC 时 5M 完全不通（发送无 ACK → 重发 →
  bus-off），2M 有足够裕量可过；根因是收发器环回延迟吃掉 8 tq/25 ns 下的采样
  裕量，发送端需要 TDC 把求值点后推。**TDC 只能在 init 模式写**，在
  `MX_CAN1_Init()` 里必须放在 `FDCAN_Init()` 之后、`FDCAN_Start()` 之前；offset
  与 filter 都用数据域 tseg1。
- 仲裁域统一 40 个时间量子：旧协议保持 87.5%（34/5，总线行为不变），CYBERBEAST
  用 80%（31/8，与 ODrive 一致），FD 数据域 5M 为 8 tq/75%。扩展帧过滤器接受
  全部扩展帧、Dest 由软件过滤（1M 满总线约 2k 帧/s，40 kHz 轮询能消化）。
- 改 `can_prot`/`can_baud`/`can_id` 后必须断电重启，`system.can_prot_active` 可
  核对；`action.save` 写的是新参数值，**运行中的物理层不变**（下次上电才切换）。
- **发送停滞自愈**（`can.c:can_busoff_service()`）：判据是连续约 2 s 内 TEC 一次
  都没下降且 `TXBRP` 仍有挂起请求，此时写 `TXBCR` 取消挂起请求并强制冷却约 1 s
  让栈重排。不能只看 `TEC>127`（错误被动但可被 ACK 的节点会自己回落，无条件
  取消会把正常应答都掐掉）；只置/清 `CCCR.INIT` 无效（挂起请求仍留在 TXBRP）；
  FIFO 模式下 `TXBCR` 每次只取消队首，需要按节拍重试。正常（TEC=0）时这段完全
  不运行。诊断量在 `telemetry.can_tec/rec/lec` 等和 OD `0x200F`；总线自愈状态
  用 `tools/canopen_test.py bus` 判定。
- ⚠ **上位机用错波特率会让设备进 error-passive/bus-off**：适配器速率与设备发送
  速率不一致时这些帧没人 ACK，TEC 上升，发送请求堆积。把上位机改回正确速率后
  等待自动恢复或 `action.reboot`；`rmc --can probe` 只监听不发帧。出现连续
  ACK 错误先查物理层：总线两端各 120 Ω（别把适配器自带终端并联成 40 Ω）、
  共地、电机大电流不走 CAN 地/屏蔽。

### 代码结构与调度

`can.c`（时钟/引脚/NBTP/DBTP/消息 RAM/滤波/`can_send_frame`）、`can_proto.c`
（协议表与分发、时基）、`can_mit.c`（旧 11-bit）、`can_cyberbeast.c/.h` 与纯编解码
`can_cyberbeast_codec.h`。**控制帧**（MIT/CSP/CSV/TORQUE/CURRENT、START/STOP/
SAVE/RESET/ESTOP、各 QUERY）在 `can_tx_rx()`（控制 ISR）；**慢帧**（SDO 参数
读写、描述符请求）进 `cb_defer_ring`（深度 4）由主循环 `cb_poll()` 执行，控制帧
到达时先排空队列以保证“写参数→save/start motor”的顺序；描述符流式发送也在
主循环（2 帧/ms）。发送因此有两个上下文（中断应答/心跳 + 主循环 SDO 应答），
`can_send_frame()` 用 PRIMASK 临界区包住 `FDCAN_AddMsgToTxFifoQ()`（先读
PutIndex 再写消息 RAM，被抢占会踩帧）。新增协议 = 一个 `can_protocol_t` + 一个
`can_prot` 枚举值，不动硬件层。

**LEGACY 所有浮点/整数字段统一小端**：布局与 CYBERBEAST 的同名 Classic 帧相同
但字节序相反。两套协议各自解帧（CyberBeast 按大端，`can_mit.c` 按小端），解出
值后都调 `cb_apply_pos_values/vel_values/torque_frame/current_frame` 复用同一套
限幅/NaN/单位处理，避免两套协议漂移；`tools/test_can_cyberbeast.c` 只测
CYBERBEAST codec，改动 legacy 解码要补对应 host 回归。旧协议 `CAN_OP_CONTROL`
的 reset/erase/reboot 只在门极关闭时置 pending，flash 操作仍在主循环；门极
使能时直接忽略（主机先停机）。

### CANopen（CiA 402）与 rmc

- **对象字典唯一真源是 `canopen/od.json`**。`make canopen` 生成 `OD.h`/`OD.c`、
  EDS 与 `tools/rmc/rmc/canopen_od.py`；`make check` 校验四份是否过期。EDS 版本由
  `device.eds_version`（SemVer）管理，生成 `FileVersion/FileRevision`、
  `RevisionNumber` 与 0x1018:03 由 `device.revision` 统一生成；改 OD 时同步升
  版本并更新 `canopen/CHANGELOG.md`，发布 `eds-vX.Y.Z` tag 附带 EDS 和 SHA-256。
  major=不兼容（对象重排/删除/改类型、访问权限、单位/语义、默认 PDO 映射），
  minor=向后兼容新增，patch=仅描述/注释。
- **固定单位，不支持 CiA 402 factor group**：`0x608F` 报的是每输出轴转的用户
  单位数，不是物理编码器计数；`0x6091` 固定 1:1 只读（齿轮比折进单位，真实 GR
  在 `0x2000:08`）；位置/速度/加速度都按这套用户单位换算，未实现的 modulo/
  速度/加速度对象访问会 abort。不要加 factor group 支持。
- CANopen 下没有串口菜单，**标定唯一入口是 `0x2011:00` 写 `"CALI"`**（状态在
  `0x2012`），前置条件门极关闭 + CiA 402 未使能，否则静默忽略；
  `tools/canopen_test.py calibrate` 或 `rmc action.calibrate()` 会先失能。
- 恢复出厂 `0x1011:01="load"` / `0x2010:00="ERAS"`。`0x1018:01 vendor_id` 保持 0
  （不要借用别家 ID；身份用 product_code/revision/serial 与 0x1008/0x100A 表达）。
- `rmc motion csp|csv` 用默认 PDO 映射（每个周期发 RPDO + SYNC，TPDO1/2 取状态）；
  **主站改默认映射时要同步改 `tools/rmc/rmc/canopen.py` 的 COB-ID/布局**。EDS 的
  COB-ID 用 `$NODEID+...` 表达式（`od.json` 的 `eds_default`），OD/`OD_RAM` 里
  仍存节点无关基址。常用对象与派生量换算以 `canopen/od.json`/`canopen.py` 为准。
- SDO 支持 expedited + segmented；`od.x<index>.<name>` 暴露全量 OD。恢复出厂后
  多圈位置要重启/回零（双编量程有限），参见配置持久化/用户文档。

### CYBERBEAST 实现范围与接口契约

消息类型表与逐字段编解码见 `can_cyberbeast.c` / `can_cyberbeast_codec.h`；下面
是容易踩的契约：

- MIT 的 `p_des/v_des/kp/kd/t_ff` 是**输出端 1:1**；TORQUE 线上电机端 N·m、
  CURRENT 电机端 A，内部换算成输出端 `t_ff`；心跳/QUERY_POS_VEL 的 pos/vel 是
  电机端 turns。`TORQUE`/`CURRENT` 帧会把 `v_des` 置 0，所以不触发堵转的阻抗
  判据。
- `P_MAX/V_MAX/KP_MAX/KD_MAX` 为 0 时的语义：**`p_max=0` 是“关掉软限位”，不是
  位域无限**，MIT 位置位域固定按 ±12.5 rad 编解码（`CB_MIT_POS_MAX`）；兜底成
  1.0 会让出厂设备量程缩到 ±57° 且主站按 12.5 编解码时命令/反馈整体差 12.5 倍
  且不报错。`v_max/kp_max/kd_max` 为 0 时位域按 1.0 兜底（它们不是“不限”，出厂
  值非 0；写 0 等于把对应位域压到 1.0）。**位域量程 ≠ 可达力矩**：`I_MAX·KT·GR`
  仍是物理上限，量程内超限命令只是让 `i_q` 停在 `i_max`。
- **MIT 力矩满量程是独立参数 `config.mit_tau_max`**（0 退回老行为
  `I_MAX·KT·GR`），响应电流满量程为 `I_MAX·GR`；`command.t_ff`/TORQUE/CURRENT/
  旧协议 `SET_TFF` 用同一个上限。上位机必须读 `config.mit_tau_max` 后按同一值
  编解码，否则力矩整体按比例错。
- 心跳目的地址是**主站 ID**（从收到的帧学 Source，复位/上电清零期间用默认
  `config.can_master`）；主站 ID 不是默认值时，必须先发一帧心跳才会改发到自己的
  ID；不要在台架按 `dest==本机` 过滤心跳。`0x44` 母线电流、`0x47` 功率是估算值；
  写 ACK 不含成败（见 endpoint 协议）。SDO 值小端，Classic 下 >4 字节走分段写。

### 与 JointSDK 的现状

`jsdk_context_configure()` 仍会失败：它要求 7 个 ODrive 路径，**本工程刻意不加
这些别名**（客户改 JointSDK 适配），现阶段用 `jsdk_context_desc_fetch()` +
`jsdk_joint_param_get/set()` 访问参数，控制用 MIT/TORQUE/CURRENT。描述符仍是纯
ASCII、动作端点为 `function` 类型，可直接被 SDK 的 `cb_jsondesc_parse` 解析；
改 `params.json` 后需在 SDK 环境重跑一次确认（不要用固定端点数量/长度断言）。
`0x61` START 在 `pre_calibrated` 未完成时被忽略（见标定门禁）。

### 台架注意

- 5M 必须开 TDC；仲裁域采样点不要随意改，适配器为 75% 时 1M 采样余量会明显
  变小。
- `config.can_timeout` 的单位是**毫秒**（0 关闭），内部与 `controller.timeout`
  控制周期比较；`telemetry.can_timeout_count` 报的是控制周期数（饱和在
  `can_timeout×40`）。主站必须快于租约（旧版是 25 ms/40 Hz，已改为 100 ms 量级）。
- 写 ACK 无成败位：只读端点、类型不符、`require` 不满足照样 ACK，必须读回；
  越界写会钳到 min/max，NaN 被丢弃，宽度不符被丢弃，TORQUE 超大值钳到
  `config.mit_tau_max`，NaN 帧忽略。读 `action.*` 会执行动作（除 `require`
  不满足返回 `EP_ERR_STATE`）。
- 台架脚本 `tools/cb_bench.py` 的收发周期很关键：早期版本因串口 timeout 实际
  只有约 20 Hz、比命令超时还慢，导致“命令没反应”的假象；先数自己发了多少帧。
- 物理层（只两端 120 Ω、共地等）与 bus-off 自愈见上；改 `can_prot`/`can_baud`/
  `can_id` 必须重启，`action.save` 不改变运行期物理层。

## 测试

自动检查：`make check`（生成物/文档最新 + `tools/repo_contracts.py`）、
`make hosttest`（`Makefile` 列出的全部 C 主机测试：prefs/CAN/运动/保护律/
编解码/endpoint 协议/CANopen/CiA402/精确多圈位置）、`make`（编译+链接）。`make hosttest`
的覆盖内容由 `Makefile` 和 `tools/test_*.c` 维护，本文不再复制清单；新增/改动
协议、保护律或持久化时补对应 host 测试。

上位机侧：`python tools/test_mc_ep_can.py`（或 `make hosttest-py`，需
`python-can`，用 virtual 总线模拟从机，覆盖描述符流、分段读写、动作端点、
只写端点、Classic/FD 帧长；通过 `mc_ep.py` shim 测 `rmc` 传输）。
`tools/rmc/tests/`（`make hosttest-rmc`，需 `pytest python-can`）覆盖属性树、
补全、backup/restore 和 CLI 解析。Windows 用 MSYS2 bash 构建（Chocolatey 的
make 走 cmd，`mkdir -p` 会失败）：

```bash
export PATH="/d/Debug/arm-gnu-toolchain-15.2.rel1-mingw-w64-x86_64-arm-none-eabi/bin:$PATH"
make -j8
```

改协议/描述符时用 JointSDK 的 `cb_jsondesc_parse.c` 解析 `rmc descriptor` 导出
的 JSON，确认 `rc=0`、类型/权限正确。

**改 endpoint/持久化后的最小台架核对**（完整操作清单随版本演变，见
`docs/USER.md`/工具帮助；下列是必须人工过的项）：

1. `tree`、`set/get` 读写与限幅；只读端点写返回只读错误；**动作端点读也会执行**
   （测试其 `require` 门禁，不要期待“只写”状态码 5）。
2. `call action.save` 后 `save_status`/`prefs_sequence` 正确；门极使能时保存被拒；
   断电和保存瞬间断电后配置完整。
3. 描述符变化后旧 CRC 返回 `EP_ERR_VERSION`，主机重连/重下描述符后正常；CRC
   错帧被丢弃且后续通信正常。
4. `action.reset_config`/`erase_config` 在门极关闭时成功并自动重启，重启后
   符合出厂默认/`prefs_loaded` 语义；门极使能时返回状态 6。
5. `config.pre_calibrated` 门禁、OV/UV/温度/过载/堵转阈值、`input_mode` 与速度
   限制开关的台架行为符合代码（逐项见 `params.json` 与用户手册）。
6. USB 复合设备（CDC + vendor）两条传输同时可用且不干扰 FOC；CANopen 与 legacy
   入口的保存/恢复出厂可用。
7. 改了外环/齿槽：`action.cogging_calibrate` 与 `system.cogging_amp`/
   `cogging_mismatch` 合理，“设参数+标定→OTA→读回”保留表。
8. bootloader：`action.enter_bootloader_mode`（或菜单 `b`）能进升级模式，`blcan.py
   sync` 拿到 ACK 且超过 30 s 不跳回 App（IWDG 被喂住）；`upgrade --erase auto`
   后 App 启动且 `prefs_loaded`/`prefs_sequence`/配置/标定保留、描述符自检通过；
   门极使能时进入动作被拒。

## 烧录（J-Link，可靠流程）

不要用 `JLink.exe loadfile` 或 UV4 默认设置直接烧这块板（SWD 读回不稳，可能
“看起来成功”实际跑旧镜像）。可靠流程就是 `tools/flash_jlink.py`：250 kHz、
分块写、逐块回读比对、重试、整片校验；`--erase` 会清配置页（之后必须重新标定
并 `action.save`）。脚本最后 `r`+`g`；烧完核对 `system.prefs_loaded`/
`prefs_sequence`/`config.kt` 并做描述符自检。优先走 CAN OTA（见 Flash/OTA 一节），
J-Link 失败后先手工复位再判断现象。

## 发布检查表

- [ ] `FW_VERSION_MAJOR/MINOR/REVISION/UNRELEASED`（`main.h`）、
      `EP_PROTOCOL_VERSION`、`PREFS_SCHEMA` 是否变化已确认；`UNRELEASED` 只在
      预发布构建为 1；`params.json` 的 `protocol_version` 与 `endpoint.h` 的
      `EP_PROTOCOL_VERSION` 一致（生成器当前把期望值写死，改版本时要一起更新）。
- [ ] ID 注册表只追加，没有复用/重排/手填 `next_id`。
- [ ] `make check` 通过，生成物与文档一起提交。
- [ ] **CANopen 一致性**：`make hosttest` 里的 `test_canopen`/`test_cia402` 通过，
      且台架 `python tools/canopen_test.py odcheck` PASS（EDS/OD 与固件逐对象一致；
      默认 PDO 映射或 0x6502 有变动时必须重跑）。
- [ ] **CANopen EDS 版本**：改 OD 时按 SemVer 更新 `device.eds_version`/`eds_date`，
      同步 `canopen/CHANGELOG.md`，发布说明写明 EDS 版本并打 `eds-vX.Y.Z` tag。
- [ ] GNU Make 和 Keil AC6 都能干净构建；`make size` 镜像 < `0x0807C000`。
- [ ] `make hosttest` + 台架最小核对通过（含 USB 复合设备两条传输）。
- [ ] 改了齿槽/外环：`action.cogging_calibrate` 与齿槽指标合理，OTA 闭环保留表。
- [ ] bootloader 擦除范围确认（`--erase auto`，**不是** mass）；OTA 闭环验证通过；
      bootloader 侧 `OPENBL_IWDG_Refresh()` 仍喂狗。
- [ ] [README](README.md) 版本矩阵与 `docs/USER.md` 同步更新；客户可见接口变化
      写进发布说明。

## 接口变更规则

对外契约：endpoint 协议、描述符、配置记录格式、CANopen OD/EDS。

- **endpoint 协议**语义变化 → `EP_PROTOCOL_VERSION` +1（当前 2；v2 增加 bit14
  读写标志，移除 v1 的“空 payload 即执行”）。**例外**：动作端点重新接受“读”
  执行（对齐 ODrive/JointSDK）是兼容放宽——写路径不变，所以没有升版本。
- **描述符**内容变化 → CRC 自动变，旧上位机会收到 `EP_ERR_VERSION`。改名不改
  ID；改单位/含义用新 ID + 迁移。
- **配置格式**变化 → `PREFS_SCHEMA` +1 + 迁移函数（不要同 ID 改类型/长度）。
- **CANopen OD/EDS** 变化 → 按 SemVer 更新 `device.eds_version` 与
  `canopen/CHANGELOG.md`，`make canopen` 生成 EDS 版本/日期；默认 PDO 映射变更
  时同步 rmc。
- **Flash 分区**变化 → 必须重新验证 bootloader 契约（擦除范围、IWDG、向量表）。
- 每次变化同步更新 [README](README.md) 的版本矩阵和本手册对应章节；`params.json`
  的 `protocol_version` 与 `EP_PROTOCOL_VERSION` 必须同步。
