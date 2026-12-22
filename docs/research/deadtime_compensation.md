# 死区补偿：文献与开源实现调研

## 文献与 GitHub 实现对照（2026-12 补做）

> 实现与台架评估在 2026-11-21 的 commit f8c64da 已经完成。本节补上“动手前先做文献
> 调研、再看 GitHub 有没有成熟实现”这一步，用来核对上面的设计选择是否与主流一致、
> 哪些值只是本机的经验值，以及还有哪些值得后续尝试的方向。本节不改代码，只记录调研。

#### 1. 文献：误差模型、补偿位置与过零难题

一个桥臂在一个 PWM 周期内的平均电压误差可写成

```
Δv_x ≈ −Ve·sign(i_x)，Ve ≈ (t_d/T_pwm)·V_dc + 器件压降/开关延迟的等效项
```

其中 `T_pwm` 是一个开关周期，`t_d` 是死区时间。前半项由定时器决定；后半项包含开关管
导通压降、续流二极管压降、开通/关断延迟以及寄生电容在过零附近的影响，随器件、温度
和电流变化（经典模型见 [Murai 1987](https://doi.org/10.1109/TIA.1987.4504998)、
[Choi & Sul 1996](https://doi.org/10.1109/63.486169)，近年综述见
[Chatterjee 2025](https://doi.org/10.1109/OJPEL.2025.3600262)）。所以 `Ve` 不能只按
定时器寄存器算 —— 本工程用 d 轴静态 V/I 拟合的截距 V0 标定 `config.dt_comp`，
`0.00333` 的硬件死区之外剩下的约 `0.005` 就是在吸收这些项，这也是上一节台架表的做法。

文献对“补在哪里”有两类，作用不同：

- **在 PWM/占空比域前馈**（逐桥臂或 alpha-beta）：让实际输出电压回到指令值，直接
  消除电压扰动。Murai、Choi & Sul、MESC 和本工程都属于这一类；Sukegawa 1991 在
  dq 参考电压上前馈，也属于“改指令让实际输出正确”这一大类，只是插入点在坐标变换
  之前。
- **在模型/估计侧修正**：用电流符号修正上报给观测器/模型的电压，让估计器拿到诚实的
  电压。VESC 的 `update_valpha_vbeta()` 属于这一类（见下表），它不改变开关时刻。

本工程在 PWM 域补，是因为台架现象是“小电流时 `Kp·err` 抵不过恒定电压损失、要等
积分器”。这段损失在物理输出上；只修估计侧不会让电流环变快。反过来，如果以后加电压
前馈、观测器或弱磁计算，它们也应当看到补偿后的电压，否则模型里仍带着 V0。

文献里反复出现的难点：

- **电流极性检测**（[Chatterjee 2025](https://doi.org/10.1109/OJPEL.2025.3600262)
  把过零极性检测列为核心难题）：相电流过零时 ADC 采样叠加纹波，硬 `sign()` 会每拍
  翻转。用滤波后的 `i_d/i_q` 反变换（[Wang 2008](https://ieeexplore.ieee.org/document/4522967)、
  VESC）或预测下一拍电流（motulator）能缓解，但会引入相位滞后或预测误差。
  本工程没有加滤波/预测，而是用 `clamp(i/tol)` 的线性过渡 + 把 `tol` 取到比采样时刻
  电流纹波大；台架对 `tol` 的扫描（0.2 A 残差 ×10、0.5 A 最好、1.0/2.0 A 被稀释）
  就是这类平滑符号的验证。motulator 用 `2/pi·atan(i/(0.03·base.i))`（其示例注释
  说这是 Hinkkanen 2010 的处理方式），物理上对应功率器件寄生电容在过零附近的平滑
  效应，与线性过渡的目的相同。
- **过补偿/极性错误会走向不稳定**：[Urasaki 2005](https://doi.org/10.1109/TPEL.2005.854046)
  的自适应补偿电压（在线调整 DTCV 幅值）和各类在线参数辨识的动机，就是固定 `Ve`
  在不同工况/器件下会偏。本工程用 V/I 截距标定 + 参数上限 `0.012`，并在台架上实测到
  `frac = 0.016` 时低偏置相位从 −90° 翻到 +96°（残差 ×18；`0.020` 时 ×44）；与文献的警告一致：
  这不是“越大越好”的补偿，必须在 V0≈0 处标定。
- **零电流钳位（zero-current clamping）**：过零附近补偿电压方向不可靠、器件压降
  非线性，可能出现电流被钳在零附近的现象（[Wang 2008](https://ieeexplore.ieee.org/document/4522967)、
  综述及 2024 年的 SVPWM 方法都在处理它）。本机的 0.6~3 A 静态 V/I 拟合到 V0≈0，
  说明在该电流段 `−Ve·sign(i)` 是主要项；但换 SiC/FET 或换电流等级后要重新确认，
  不能假定过零模型不变。

#### 2. GitHub 上可对照的实现（2026-12-19 核对的 revision）

| 项目 | 做法（插入点、符号、边界） | 对本工程的启示 |
|---|---|---|
| **VESC** `vedderb/bldc` `966740d3`，`motor/mcpwm_foc.c`（`update_valpha_vbeta()`，约 [L5099-L5124](https://github.com/vedderb/bldc/blob/966740d3de2dc5202386ae061565edfeae66f022/motor/mcpwm_foc.c#L5099-L5124)） | 用滤波后的 `i_d_filt/i_q_filt` 先反 Park 得 alpha-beta、再反 Clarke 得相电流，硬 `SIGN()` 后重新投影到 alpha-beta；`mod_alpha -= sign_alpha * foc_dt_us*1e-6*foc_f_zv`，`mod_beta -= ...`。注释明确“不用于控制开关时刻”，修的是上报/模型用的 `mod_alpha_measured`、`v_d/v_q` 等 | 滤波电流可避开原始纹波，但有相位滞后；补偿位置在电压模型侧，与本工程的 PWM 域补偿互补。若将来使用这些电压做观测/弱磁，要保证它们也包含死区修正 |
| **MESC** `davidmolony/MESC_Firmware` `a0ccf013`，`MESC_Common/Src/MESCfoc.c`（[DTC L1282](https://github.com/davidmolony/MESC_Firmware/blob/a0ccf013ce60af206b81b066089535b06061640d/MESC_Common/Src/MESCfoc.c#L1282-L1303)、[`getDeadtime` L2410](https://github.com/davidmolony/MESC_Firmware/blob/a0ccf013ce60af206b81b066089535b06061640d/MESC_Common/Src/MESCfoc.c#L2410)） | 逐相在 `CCRx` 上加减固定计数 `deadtime_comp`；阈值是相电流 −0.03 A 的硬切换（`I < -0.030` 减、`>-0.030` 加），没有平滑过渡。另有 `getDeadtime()`：顺序抬一相占空比直到检测到相电流，用实测值代替 `DEADTIME_COMP_V` | 与本工程同为逐桥臂、定时器计数域；但它过零是硬切换。`getDeadtime()` 是“实测有效死区”的现成思路，可作为将来自动标定的参考 |
| **motulator** `Aalto-Electric-Drives/motulator` [PR #235](https://github.com/Aalto-Electric-Drives/motulator/pull/235) | 在控制 PWM 里做占空比前馈，误差模型 `t_d/(2T_s)·sign(i)`；平滑符号用 `2/pi·atan(i/(0.03·base.i))`；显式处理短于死区的脉冲、钳位桥臂、跨采样周期的 blanking；前馈用预测到下一周期中点的电流；同时把同一误差模型用于“真实电压”的计算/观测 | 工程约束考虑得最全。本工程的 `dtc <= frac / dtc >= 1-frac` 门控是它的简化保守版（`frac` 还含器件压降，比硬件 `t_d/T_pwm` 大），后续如要精修近母线区，应参考它把“实际死区时间”和“压降当量”分开建模 |
| **moteus** `mjbots/moteus` [commit 17441c77](https://github.com/mjbots/moteus/commit/17441c77182da77e79a80fa7d07083f95a62e960)（2025-02） | **删除了** PWM 死区补偿支持。提交说明：进一步排查发现其硬件上的非线性主要来自零电流/体二极管恢复，而不是 PWM 死区；补偿在近零电流有帮助，但在非零电流反而有害，并导致上报电压不正确 | 重要的反例：死区补偿的收益与硬件强相关，不能只看“补偿了死区”就认为正确；必须在目标板、工作电流段上验证。本机的 V0 拟合和低速负结果（见上）正好做了这类验证 |
| **ODrive** `odriverobotics/ODrive`（核对 master `3a2e4dd` 及 tag `fw-v0.5.6`/`fw-v0.5.2rc1`） | 公开代码只有 `TIM_1_8_DEADTIME_CLOCKS` 的定时器硬件死区配置，`motor.cpp/foc.cpp` 中没有软件 DTC。本工程早先 commit 提到的 ODrive `68701584c`/`2cfde815f` 在当前公开仓库已不可达（无法取得源码），只能作为历史思路参考 | 当前 ODrive 不是一个可抄的软件 DTC 实现；这也说明“开源主流”里 PWM 域逐桥臂补偿并不多，MESC/motulator 更值得对照。两边都把死区写进定时器寄存器，但 tick 对应的时钟不同，数值不能直接互抄 |
| **SimpleFOC** `simplefoc/Arduino-FOC` | 核心库没有内置 DTC；[社区线程](https://community.simplefoc.com/t/pwm-deadtime-compensation/3767) 是原型：按电压指令是否在中心两侧给 `Ua/Ub/Uc` 加/减固定 `dtcomp`（V），近零用中心阈值，开环调波形；需要电流采样（两相重构第三相），采样噪声是主要困难 | 说明“逐相加减电压”很简单，难的是过零、采样本底和标定；我们的平滑符号 + 参数化 + host 回归比原型完整 |

几个对照结论：

- **插入点**：本工程和 MESC/motulator 一样在 PWM/占空比域前馈，直接修物理输出；
  VESC 修的是电压估计值；ODrive 当前没有软件补偿。低电流阶跃和低偏置 Bode 的改善
  （0.575→0.22~0.25 ms、568→1097 Hz）正来自 PWM 域这一插入点。
- **逐桥臂 vs alpha-beta/dq**：死区误差本来就是逐桥臂的；本工程和 MESC 直接改每相
  duty，motulator 的误差模型也是逐相 `d_err`，VESC 则在电压估计侧用 alpha-beta 投影。
  星形负载只受线电压影响，逐桥臂补偿在 `tools/test_dtc_comp.c` 里验证的是线电压
  残余；逐桥臂还会多带一个共模分量，但星形负载不需要处理它。alpha-beta 投影会丢掉
  共模分量，接近调制限幅时可能先被钳位（这也是本工程选择逐桥臂的原因之一）。
- **符号/平滑**：四条路线的差异最大。本工程用 `tol = 0.5 A` 的线性过渡，本机纹波
  2~3 A 峰峰；VESC 用滤波后的 dq 电流；motulator 用 `0.03×base.i`（基准电流）的 arctangent；
  MESC 用接近零的硬阈值。台架扫出的规则（`tol` 要大于采样时刻纹波摆幅）是可以
  迁移到其他硬件的经验：纹波变大时不能照抄别人的 0.2 A/小阈值。
- **门控/钳位**：本工程跳过 `dtc <= frac` 或 `dtc >= 1-frac` 的腿（脉宽不够开关），
  与 motulator 的短脉冲抑制/钳位腿零误差思路一致；但 `frac` 包含器件压降，因此比
  实际死区 `t_d/T_pwm` 更保守。满调制时被钉在母线的腿不补、只补另外两相，这是
  已知边界（那条腿本来没有死区误差；代价是线电压只补了两相）。
- **标定/自适应**：本工程用 d 轴 V/I 截距 V0（离线、一次性），MESC 用 `getDeadtime()`
  测有效占空比，Urasaki 用在线自适应。当前默认 0.008 与同一设计的所有单元共用；
  换 FET/板子或温度/电流范围变化后，更稳妥的是重新按 V0 标定，必要时再考虑在线辨识。
- **不要叠前馈**：器件压降已经被 `frac` 吸收，再叠一个“死区/静摩擦前馈”就是重复
  补偿；本机实测 0.016 的负阻自激就是这一风险的量化，与 moteus 删除补偿的教训同向。

#### 3. 按文献常用指标回看本工程的评估

文献对 DTC 的评估通常看电流谐波（5/7 次）、6 次转矩脉动、低速转矩/转速脉动、电流
环带宽以及过零波形。本工程已有的台架数据覆盖了其中与关节电机最相关的几项：

| 指标 | 本工程实测（上一节） | 结论 |
|---|---|---|
| 静态电压误差（V/I 截距 V0） | 0.3346 → 0.0062 V（消 98%；另一次 0.3527 → 0.0280，消 92%） | 电压域模型基本被拉直 |
| 低电流电流阶跃（0→0.5 A，`i_bw`=2000） | 0.55~0.60 → 0.22~0.25 ms | 小电流的“迟钝”明显改善 |
| 低偏置电流环 Bode（0.3 A） | 穿越 568 → 1097 Hz、PM 88.7° → 61.8° | 原来的高 PM 是死区假阻尼；补偿后拿到真实带宽 |
| 高偏置电流环（1.5 A） | 1626 → 1612 Hz、PM 67° | 补偿不在死区主导区时基本不影响，符合模型 |
| 过补偿/稳定性 | 0.012 残差翻倍、0.016 相位翻正/自激、0.016/0.020 残差 ×18/×44 | 必须标定，上限 0.012 有依据 |
| 关节运动层 | 0→0.05 rad/s 速度阶跃、`v_des=0` 保持、0.15 rad/s 匀速：开/关差异在重复性内；CSP/CSV 1 rad/s 正反向误差 −1.8%/−1.7%，位置保持 0.0001 rad | 作用域是力矩带宽/电压模型，不是低速平滑度；不要把它当 stick-slip 修复 |
| 实时开销 | `timing.total_max` +147 拍（+3.4%），`overrun` 仍为 0 | 40 kHz 中断可承受 |

尚未直接量到的文献指标是**转矩脉动/电流 THD**（现有台架记录里只有电流环残差和
速度数据，未见相电流 FFT/扭矩传感器对比）。如果以后要对外报“转矩脉动降低多少”，需要补测：
同一工况、开/关各采一段相电流做 FFT，并用扭矩传感器或高分辨率编码器测转矩/速度
谐波；这不会改变当前结论，但能让报告与文献表格一一对应。

#### 参考资料

1. Y. Murai, T. Watanabe, H. Iwasaki, “Waveform Distortion and Correction Circuit for
   PWM Inverters with Switching Lag-Times,” *IEEE Trans. Ind. Appl.*, 1987.
   <https://doi.org/10.1109/TIA.1987.4504998>
2. T. Sukegawa et al., “Fully Digital, Vector-Controlled PWM VSI-Fed AC Drives with an
   Inverter Dead-Time Compensation Strategy,” *IEEE Trans. Ind. Appl.*, 1991.
   <https://doi.org/10.1109/28.81841>
3. J.-W. Choi, S.-K. Sul, “Inverter Output Voltage Synthesis Using Novel Dead Time
   Compensation,” *IEEE Trans. Power Electron.*, 1996.
   <https://doi.org/10.1109/63.486169>
4. A. R. Muñoz, T. A. Lipo, “On-line Dead-Time Compensation Technique for Open-Loop
   PWM-VSI Drives,” *IEEE Trans. Power Electron.*, 1999.
   <https://doi.org/10.1109/63.774205>
5. N. Urasaki, T. Senjyu, K. Uezato, T. Funabashi, “An Adaptive Dead-Time Compensation
   Strategy for Voltage Source Inverter Fed Motor Drives,” *IEEE Trans. Power
   Electron.*, 2005. <https://doi.org/10.1109/TPEL.2005.854046>
6. G.-L. Wang, D.-G. Xu, Y. Yu, “A Novel Strategy of Dead-Time Compensation for PWM
   Voltage-Source Inverter,” *APEC 2008*.
   <https://ieeexplore.ieee.org/document/4522967>
7. M. Hinkkanen, L. Harnefors, J. Luomi, “Reduced-Order Flux Observers with
   Stator-Resistance Adaptation for Speed-Sensorless Induction Motor Drives,” *IEEE
   Trans. Power Electron.*, 2010. <https://doi.org/10.1109/TPEL.2009.2039650>
8. D. Chatterjee, C. Chakraborty, S. Dalapati, “An Overview on Dead-Time Distortion and
   Its Correction in PWM Inverters,” *IEEE Open J. Power Electron.*, vol. 6, pp.
   1453-1490, 2025. <https://doi.org/10.1109/OJPEL.2025.3600262>
9. K. Hu, Y. Zhao, “A Dead-Time Compensation Method for SVPWM Control Inverter of
   PMSM,” *CESPE 2024*, pp. 90-96. <https://ieeexplore.ieee.org/document/11015045>
10. 开源实现：VESC <https://github.com/vedderb/bldc>（commit `966740d3`）;
    MESC <https://github.com/davidmolony/MESC_Firmware>（commit `a0ccf013`）;
    motulator <https://github.com/Aalto-Electric-Drives/motulator/pull/235>;
    moteus <https://github.com/mjbots/moteus/commit/17441c77182da77e79a80fa7d07083f95a62e960>;
    ODrive <https://github.com/odriverobotics/ODrive>;
    SimpleFOC 讨论 <https://community.simplefoc.com/t/pwm-deadtime-compensation/3767>。

