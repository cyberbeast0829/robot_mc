/*
 * motion.c
 *
 * MOTOR_MODE 的控制律分发与串级外环（CSP = 位置环 + 速度环，CSV = 速度环）。
 *
 * 分工：
 *   - 电流环（commutate()）一行不动，仍在 40 kHz 的同一个中断里、同样的采样
 *     相位与预装载时序。外环只负责算出 i_q_des 的参考值。
 *   - 速度环 / 位置环按 config.vel_loop_prescaler、config.pos_loop_prescaler
 *     分频运行（默认 40 kHz / 5 = 8 kHz，再 / 2 = 4 kHz），相位锁在控制
 *     中断计数器上，不用额外的定时器。速度估计的滞后比这大一个数量级，
 *     所以分频不会降低外环可用带宽，反而把 ISR 平均负载降下来了。
 *   - CTRL_IMPEDANCE（MIT / legacy / 0x03 / 0x04）仍然每拍执行 torque_control()，
 *     行为与改动前逐字节一致。
 *
 * 实时性：全部在控制中断里跑，不 printf、不写 flash、不阻塞。
 */

#include "foc.h"
#include "motion_law.h"
#include "position_law.h"
#include "cogging.h"
#include "user_config.h"
#include "hw_config.h"
#include "position_sensor.h"
#include "math_ops.h"

/* 惯量标定的时长/阈值（控制周期数，40 kHz）。都远小于 IWDG(~4 s) */
#define INERTIA_T(sec)			((uint16_t)((sec)/DT))
#define INERTIA_SETTLE_CYC		INERTIA_T(0.15f)	// 起始静置
#define INERTIA_BRAKE_MIN		INERTIA_T(0.020f)	// 刹车至少这么长（别被单点噪声提前放行）
#define INERTIA_BRAKE_CYC		INERTIA_T(0.15f)	// 刹车最长时间
#define INERTIA_BREAKAWAY_MAX	INERTIA_T(0.60f)	// 试探超时
#define INERTIA_BREAKAWAY_STEP	INERTIA_T(0.008f)	// 每 8 ms 加一档
#define INERTIA_TEST_CYC		INERTIA_T(0.060f)	// 单个台阶最长时长
#define INERTIA_SKIP_CYC		INERTIA_T(0.008f)	// 丢掉电流环建立时间
#define INERTIA_MIN_SAMPLES		20u					// 少于这个数认为拟合不可信
/* 下面的阈值必须明显高于静止时的 PLL 速度噪声，否则一上电就"检测到在动"，
 * 或者试探阶段一拍就误判成已突破摩擦。**实测**（2026-11-06，编码器原始计数
 * σ≈6 count，`pll_bandwidth 2000`）：静止时 |pll_velocity| 峰值 ±0.18 rad/s
 * （输出轴）、σ≈0.044 —— 所以阈值取 0.35 才有 2x 余量（带宽开 3000 时峰值
 * ±0.23 仍然够）。取 0.15 会让突破电流被噪声误判成最小档 0.05 A，随后两个
 * 测试台阶（1.5x/2.5x）只有 0.075/0.125 A，拟合出的加速度全是噪声
 * （status 6）。细节见 docs/DEV.md 的"编码器速度 PLL" */
#define INERTIA_V_IDLE			0.35f				// 认为关节静止：窗内最大速度低于它
#define INERTIA_V_BREAK			0.35f				// 判定"动了"的输出轴速度
#define INERTIA_V_STOP			0.25f				// 刹车到低于它就算停了（同样要高于噪声）
/* 速度硬上限（安全闸）。原来是 2.0，但本机 a≈150 rad/s² 时 13 ms 就撞上它，
 * 而前面还要跳过 8 ms 建立时间 ⇒ 每个台阶只剩 ~5 ms(200 点) 在拟合，齿隙/摩擦
 * 的瞬态全进来了（台架实测单次 J 离散 ±50%）。放到 5.0 后由位移上限 0.10 rad
 * 先触发，拟合窗口变成 ~26 ms，重复性明显变好（见 docs/DEV.md） */
#define INERTIA_V_CAP			5.0f				// 测试期间的速度硬上限（安全闸）
#define INERTIA_TRAVEL_CAP		0.10f				// 单个台阶的位移上限（rad，输出轴）
/* 试探步长。原来是 0.05 A，但本机突破电流只有 0.15~0.25 A ⇒ 只有 3~5 档可选，
 * 两台阶的 Δi 在 0.15~0.25 之间跳（±25% 直接进 J 的分母）。0.02 A 让 Δi 一致得多 */
#define INERTIA_I_STEP			0.02f				// 试探电流步长（A）
#define INERTIA_I_MAX_FRAC		0.5f				// 测试电流 ≤ 0.5·I_MAX
#define INERTIA_FIT_T			0.100f				// pos_error_fault 推荐值里用的恢复时间（s）

/* 低速 dither 的速度下限（输出轴 rad/s，约 0.19 RPM）。CSP 到位后位置环输出
 * 仍有量化/测速噪声引起的微小 v_setpoint；若只判 |v_setpoint|>0，dither 会
 * 一直开着，在静止保持时注入 100 Hz、0.2 A 的转矩纹波（实测 i_q σ 0.06→0.26 A）。
 * 0.02 远低于 1 RPM（0.105 rad/s），不影响 1 RPM 的低速抑振。 */
#define DITHER_V_MIN			0.02f

/* CSP 到位保持死区的速度条件。位置误差进入 config.pos_deadband 后，只有
 * 位置前馈和实测速度都接近零才冻结位置环；否则正常跟踪。前馈门限同时
 * 保证连续 CSP 轨迹/帧间前馈不会被死区吃掉。 */
#define POS_DEADBAND_VFF_MAX	0.005f		/* 约 0.05 RPM，低于它才允许进入保持 */
#define POS_DEADBAND_VMEAS_MAX	0.05f

/* GR 可以在运行期改（config.gr），所以每拍重算；非法值退化为 1，
 * 免得除零把速度反馈变成 inf 灌进电流环 */
static float inv_gear_ratio(void)
{
	float gr = GR;
	return (gr > 0.0f) ? (1.0f / gr) : 1.0f;
}

/* ---- 精确多圈位置 / 局部坐标系 ------------------------------------------
 * count_multi 是 int64 绝对电机计数；控制只使用"当前计数 - 局部原点"这个
 * 整数差再转 float。原点随转子平移，使局部角度始终只有几十圈，float 分辨率
 * 保持在 0.5 count 以内。p_des 仍是绝对输出轴 rad（协议/遥测兼容），局部
 * 目标由绝对目标换算得到。 */
#define POS_FRAME_MAX_TURNS 32

static double motion_inv_gr_d(void)
{
	float g = GR;
	return (g > 0.0f) ? (1.0 / (double)g) : 1.0;
}

static float motion_local_position(const ControllerStruct *controller,
                                   const EncoderStruct *encoder, float inv_gr)
{
	/* motion_frame_sync() 保证差值不超过 POS_FRAME_MAX_TURNS 圈，远小于
	 * 2^24，先转 int32 再转 float 是精确的；这里不用软件双精度。 */
	const int32_t d = (int32_t)(encoder->count_multi - controller->pos_origin_counts);
	return (float)d * (TWO_PI_F / (float)ENC_CPR) * inv_gr;
}

static float motion_target_local_counts(const ControllerStruct *controller, float inv_gr)
{
	(void)inv_gr;
	return (float)(pl_delta_counts_to_rad_d(controller->p_target_counts
	                                        - controller->pos_origin_counts, ENC_CPR)
	               * motion_inv_gr_d());
}

/* p_des（绝对输出轴 rad）-> 局部 rad。只有 p_des 或原点变化时才做 double
 * 减法，避免在 40 kHz 控制中断里每拍都跑软件双精度。 */
static float motion_target_local_abs(ControllerStruct *controller, float inv_gr)
{
	if ((controller->p_des != controller->p_des_local_src)
	    || (controller->p_des_local_src_seq != controller->pos_frame_seq)) {
		controller->p_des_local = (float)((double)controller->p_des
		                                  - controller->pos_origin_out_rad);
		controller->p_des_local_src = controller->p_des;
		controller->p_des_local_src_seq = controller->pos_frame_seq;
	}
	(void)inv_gr;
	return controller->p_des_local;
}

static float motion_target_local(ControllerStruct *controller, float inv_gr)
{
	if ((controller->ctrl_mode == CTRL_POSITION) && controller->p_target_from_counts) {
		float target = motion_target_local_counts(controller, inv_gr);
		controller->p_des_local = target;
		return target;
	}
	return motion_target_local_abs(controller, inv_gr);
}

static void motion_frame_translate(ControllerStruct *controller, float d)
{
	/* 所有局部位置状态一起平移；速度、加速度、时间不变。 */
	controller->pos_hold_des += d;
	controller->inertia_pos_start += d;
	ml_trap_translate(&controller->pos_trap, d);
	ml_posf_translate(&controller->pos_filter, d);
	ml_scurve_translate(&controller->pos_scurve, d);
}

static void motion_frame_sync(ControllerStruct *controller,
                              const EncoderStruct *encoder, float inv_gr)
{
	const int64_t now = encoder->count_multi;
	if (!controller->pos_frame_valid) {
		controller->pos_origin_counts = now;
		controller->pos_origin_out_rad = pl_counts_to_out_rad_d(now, ENC_CPR, motion_inv_gr_d());
		controller->pos_frame_seq++;
		controller->pos_frame_valid = 1;
		return;
	}
	const int64_t limit = (int64_t)POS_FRAME_MAX_TURNS * (int64_t)ENC_CPR;
	const int64_t d = now - controller->pos_origin_counts;
	if ((d > limit) || (d < -limit)) {
		controller->pos_origin_counts = now;
		controller->pos_origin_out_rad = pl_counts_to_out_rad_d(now, ENC_CPR, motion_inv_gr_d());
		controller->pos_frame_seq++;
		const float shift = (float)(pl_delta_counts_to_rad_d(d, ENC_CPR) * motion_inv_gr_d());
		motion_frame_translate(controller, -shift);
	}
	(void)inv_gr;
}

static void motion_pos_limits_local(const ControllerStruct *controller, float *lo, float *hi)
{
	if (!(P_MAX > P_MIN)) {
		*lo = -3.40282347e+38f;
		*hi =  3.40282347e+38f;
		return;
	}
	*lo = (float)((double)P_MIN - controller->pos_origin_out_rad);
	*hi = (float)((double)P_MAX - controller->pos_origin_out_rad);
}

static int prescaler(int value)
{
	if (value < 1) { return 1; }
	if (value > MOTION_PRESCALER_MAX) { return MOTION_PRESCALER_MAX; }
	return value;
}

/* 输入整形模式的取值清洗：越界或不支持的模式（MIX_CHANNELS / MIRROR /
 * TUNING）按 PASSTHROUGH 处理 —— 宁可"没整形"，也不能让关节因为一个无效参数
 * 彻底不动。controller->input_mode_override 优先于 config.input_mode
 * （CANopen 的 PP/PV 需要按模式强制 TRAP_TRAJ / VEL_RAMP）。 */
static uint8_t input_mode_now(const ControllerStruct *controller)
{
	int m = (controller->input_mode_override != INPUT_MODE_USE_CONFIG)
	        ? (int)controller->input_mode_override : INPUT_MODE;
	if ((m < 0) || (m > INPUT_MODE_SCURVE)) { return INPUT_MODE_PASSTHROUGH; }
	if ((m == INPUT_MODE_MIX_CHANNELS) || (m == INPUT_MODE_MIRROR)
	    || (m == INPUT_MODE_TUNING)) {
		return INPUT_MODE_PASSTHROUGH;
	}
	return (uint8_t)m;
}

/* 位置跟随误差故障的推荐阈值：
 *   e_recover = ½·a_max·T²      T 秒内能把静止的关节拉回来的位移（a_max = KT·GR·I_MAX/J）
 *   e_limit   = ½·V_MAX/POS_GAIN 再大位置环就必然被速度限幅饱和，故障永不触发
 * 取较小值；惯量未标定时只用 e_limit。 */
static void update_pos_fault_suggest(ControllerStruct *controller)
{
	float v = V_MAX > 0.0f ? V_MAX : 1.0f;
	float pg = POS_GAIN > 0.0f ? POS_GAIN : 1.0f;
	float suggest = 0.5f * v / pg;

	if (INERTIA > 0.0f) {
		float accel_max = KT * GR * (I_MAX > 0.0f ? I_MAX : 0.0f) / INERTIA;
		float recover = 0.5f * accel_max * INERTIA_FIT_T * INERTIA_FIT_T;
		if (recover < suggest) { suggest = recover; }
	}
	controller->pos_fault_suggest = suggest;
}

/* 进入一个新的控制律时播种状态：不清的话，速度环积分、斜率限制器、位置前馈
 * 都会带着上一个模式的残留，表现是切换瞬间的一下顿挫或冲车。 */
static void motion_seed(ControllerStruct *controller, const EncoderStruct *encoder, float inv_gr)
{
	controller->vel_integ = 0.0f;
	controller->pos_fault_t = 0.0f;
	controller->pos_err = 0.0f;
	controller->vel_err = 0.0f;

	/* 从实测速度起步：CSV 的阶跃变成“从当前速度开始拉”，CSP 也不会因为
	 * 速度环从零速开始而先顿一下 */
	controller->v_setpoint = encoder->velocity_fast * inv_gr;
	controller->v_target = controller->v_setpoint;

	/* 位置前馈按帧差分，切换模式时丢弃上一帧的参考与时间戳 */
	controller->pos_ff = 0.0f;
	controller->pos_ff_last = controller->p_des;
	controller->pos_ff_cycle = controller->loop_count;

	/* 输入整形状态：POS_FILTER / TRAP_TRAJ / S 曲线下一拍都从实测位置、
	 * 零速度重新起步（planned/seeded = 0 就是"还没规划"的标志） */
	controller->pos_filter.seeded = 0;
	controller->pos_trap.planned = 0;
	controller->pos_trap.t = 0.0f;
	controller->pos_scurve.planned = 0;

	/* 切到位置环时如果已经站在限位外：冻结位置参考（零速保持原地），
	 * 不要去追那个可能很陈旧的 p_des —— 那会立刻拉出一大段误差，表现为
	 * "一进门就自己往回冲"。
	 * 例外：p_des 本身也在界外（只可能是在界外时写下的"往回收"目标，
	 * 例如限位 0..10、当前 15、目标 12）——那是明确指令，直接跟踪。
	 * 主站给新目标、或关节自己回到界内后解除。 */
	controller->pos_hold = 0;
	controller->pos_deadband_hold = 0;
	if (controller->ctrl_mode == CTRL_POSITION) {
		float p_out = motion_local_position(controller, encoder, inv_gr);
		float target_local = motion_target_local(controller, inv_gr);
		float lo, hi;
		motion_pos_limits_local(controller, &lo, &hi);
		if (ml_pos_outside(p_out, lo, hi)
		    && !ml_pos_outside(target_local, lo, hi)) {
			controller->pos_hold = 1;
			controller->pos_hold_des = target_local;
			controller->pos_hold_des_abs = controller->p_des;
			controller->pos_hold_target_counts = controller->p_target_counts;
		}
	}
}

/* ---- 惯量标定 ---------------------------------------------------------
 *
 * 输出侧模型：J·dω/dt = KT·GR·i_q − c（c = 重力 + 库仑摩擦，常值）。
 * 同一个方向上打两个电流台阶、分别拟合加速度，斜率里 c 被消掉：
 *
 *     J = KT·GR·(i_hi − i_lo) / (a_hi − a_lo)
 *
 * 条件：门极已开（MOTOR_MODE）、关节能自由转动一段行程。测试期间
 * motion_control() 独占控制权，返回前把 i_q_des 设成 0。
 * 结果只写 RAM（config.inertia），**不保存 flash** —— 由用户决定是否 action.save。 */
static void inertia_step(ControllerStruct *controller, const EncoderStruct *encoder, float inv_gr)
{
	const float v_out = encoder->pll_velocity * inv_gr;
	const float i_cap = INERTIA_I_MAX_FRAC * I_MAX;

	controller->i_q_des = 0.0f;			// 除测试台阶外一律零电流
	controller->i_d_des = 0.0f;

	switch (controller->inertia_state) {
	case INERTIA_SETTLE:
		/* 等关节停稳。用窗内最大速度判断，单点会被 PLL 噪声骗到 */
		if (fabsf(v_out) > controller->inertia_v_peak) {
			controller->inertia_v_peak = fabsf(v_out);
		}
		if (controller->inertia_cycles < INERTIA_SETTLE_CYC) {
			controller->inertia_cycles++;
			break;
		}
		if (controller->inertia_v_peak > INERTIA_V_IDLE) {
			controller->inertia_run_code = 3;			// 关节本来就在动
			controller->inertia_state = INERTIA_FAIL;
			break;
		}
		controller->inertia_i = 0.0f;
		controller->inertia_i_break = 0.0f;
		controller->inertia_cycles = 0;
		controller->inertia_state = INERTIA_BREAKAWAY;
		break;

	case INERTIA_BREAKAWAY:
		/* 每 8 ms 加一档电流，直到关节开始动 —— 这一档就是"摩擦+重力"的
		 * 等效电流，用它决定两个测试台阶（必须都明显大于它） */
		controller->inertia_cycles++;
		controller->i_q_des = controller->inertia_i;
		if (fabsf(v_out) > INERTIA_V_BREAK) {
			controller->inertia_i_break = controller->inertia_i;
			controller->inertia_cycles = 0;
			controller->inertia_next = INERTIA_TEST_LO;
			controller->inertia_state = INERTIA_BRAKE;
			break;
		}
		if ((controller->inertia_cycles % INERTIA_BREAKAWAY_STEP) == 0) {
			controller->inertia_i += INERTIA_I_STEP;
		}
		if ((controller->inertia_cycles > INERTIA_BREAKAWAY_MAX)
		    || (controller->inertia_i > i_cap)) {
			controller->inertia_run_code = 4;			// 加到上限还不动：卡住或摩擦过大
			controller->inertia_state = INERTIA_FAIL;
		}
		break;

	case INERTIA_BRAKE:
		/* 主动刹车而不是零电流滑行：滑行会让关节多走很多行程，有限位的关节
		 * 直接就撞上去了。阻尼式的小电流把它拉停，最多等 INERTIA_BRAKE_CYC */
		controller->inertia_cycles++;
		{
			float brake = -v_out;
			if (brake > i_cap) { brake = i_cap; }
			if (brake < -i_cap) { brake = -i_cap; }
			controller->i_q_des = brake;
		}
		if ((controller->inertia_cycles >= INERTIA_BRAKE_MIN)
		    && ((fabsf(v_out) < INERTIA_V_STOP)
		        || (controller->inertia_cycles >= INERTIA_BRAKE_CYC))) {
			controller->inertia_cycles = 0;
			controller->inertia_pos_start = motion_local_position(controller, encoder, inv_gr);

			if (controller->inertia_next == INERTIA_TEST_LO) {
				float lo = 1.5f * controller->inertia_i_break;
				float hi = 2.5f * controller->inertia_i_break;
				if (lo < INERTIA_I_STEP) { lo = INERTIA_I_STEP; }
				if (hi > i_cap) { hi = i_cap; }
				if (lo > i_cap) { lo = i_cap; }
				controller->inertia_i_lo = lo;
				controller->inertia_i_hi = hi;
				ml_fit_reset(&controller->inertia_fit_lo);
				controller->inertia_i_sum_lo = 0.0f;
				controller->inertia_n_lo = 0;
			} else if (controller->inertia_next == INERTIA_TEST_HI) {
				ml_fit_reset(&controller->inertia_fit_hi);
				controller->inertia_i_sum_hi = 0.0f;
				controller->inertia_n_hi = 0;
			}
			controller->inertia_state = controller->inertia_next;
		}
		break;

	case INERTIA_TEST_LO:
	case INERTIA_TEST_HI: {
		const int hi_phase = (controller->inertia_state == INERTIA_TEST_HI);
		const float i_test = hi_phase ? controller->inertia_i_hi : controller->inertia_i_lo;
		const float t = (float)controller->inertia_cycles * DT;
		const float travel = fabsf(motion_local_position(controller, encoder, inv_gr)
		                           - controller->inertia_pos_start);

		controller->inertia_cycles++;
		controller->i_q_des = i_test;

		/* 丢掉前 8 ms：电流环建立起力矩之前的数据点会把斜率拉平 */
		if (controller->inertia_cycles > INERTIA_SKIP_CYC) {
			if (hi_phase) {
				ml_fit_add(&controller->inertia_fit_hi, t, v_out);
				controller->inertia_i_sum_hi += controller->i_q;
				controller->inertia_n_hi++;
			} else {
				ml_fit_add(&controller->inertia_fit_lo, t, v_out);
				controller->inertia_i_sum_lo += controller->i_q;
				controller->inertia_n_lo++;
			}
		}

		/* 结束条件：时长到 / 走够行程（轻关节几毫秒就到） / 速度硬上限 */
		if ((controller->inertia_cycles >= INERTIA_TEST_CYC)
		    || (travel > INERTIA_TRAVEL_CAP)
		    || (fabsf(v_out) > INERTIA_V_CAP)) {
			controller->inertia_cycles = 0;
			controller->inertia_next = hi_phase ? INERTIA_DONE : INERTIA_TEST_HI;
			controller->inertia_state = INERTIA_BRAKE;
		}
		break;
	}

	case INERTIA_DONE:
		if ((controller->inertia_n_lo < INERTIA_MIN_SAMPLES)
		    || (controller->inertia_n_hi < INERTIA_MIN_SAMPLES)) {
			controller->inertia_run_code = 5;			// 台阶太短，采不到足够的点
			controller->inertia_state = INERTIA_FAIL;
			break;
		}
		controller->inertia_acc_lo = ml_fit_slope(&controller->inertia_fit_lo);
		controller->inertia_acc_hi = ml_fit_slope(&controller->inertia_fit_hi);

		float i_lo = controller->inertia_i_sum_lo / (float)controller->inertia_n_lo;
		float i_hi = controller->inertia_i_sum_hi / (float)controller->inertia_n_hi;
		if (ml_inertia_from_slopes(KT, GR, i_lo, controller->inertia_acc_lo,
		                           i_hi, controller->inertia_acc_hi,
		                           &controller->inertia_meas)) {
			INERTIA = controller->inertia_meas;	// RAM only；不写 flash
			update_pos_fault_suggest(controller);
			controller->inertia_run_code = 2;
		} else {
			controller->inertia_run_code = 6;			// 激励不足 / 斜率不可信
		}
		controller->inertia_state = INERTIA_IDLE;
		controller->i_q_ref = 0.0f;
		break;

	case INERTIA_FAIL:
	default:
		controller->i_q_ref = 0.0f;
		controller->inertia_state = INERTIA_IDLE;
		break;
	}
}

/* action.tune_gains：用已标定的惯量算外环增益并写进 RAM（不落盘，保存仍由
 * action.save 决定）。钳位值必须与 params.json 里对应参数的 min/max 一致 ——
 * 这里是直接写 __float_reg，绕过了 endpoint 层的限幅。 */
void motion_tune_gains(ControllerStruct *controller)
{
	float vg, vig, pg;

	if (!ml_tune_gains(INERTIA, KT, GR, OMEGA_C, TUNE_MARGIN, &vg, &vig, &pg)) {
		return;
	}
	VEL_GAIN = ml_clampf(vg, 0.0f, 2000.0f);
	VEL_INTEGRATOR_GAIN = ml_clampf(vig, 0.0f, 200000.0f);
	POS_GAIN = ml_clampf(pg, 0.0f, 1000.0f);
	update_pos_fault_suggest(controller);
}

void motion_control(ControllerStruct *controller, EncoderStruct *encoder)
{
	int vel_pre = prescaler(VEL_LOOP_PRESCALER);
	int pos_pre = prescaler(POS_LOOP_PRESCALER);
	const float inv_gr = inv_gear_ratio();

	/* 绝对位置（int64 计数）只在这里换算成局部 float；原点滑动时同步平移
	 * 规划器/保持状态，所有控制律用的都是同一帧的局部量。 */
	motion_frame_sync(controller, encoder, inv_gr);
	controller->theta_mech_local = motion_local_position(controller, encoder, inv_gr);

	/* 齿槽补偿标定独占控制权（与惯量标定同构）：它自己产生 i_q_des，
	 * 不走任何控制律，也不参与外环分频 */
	if (cogging_cal_step(controller, encoder)) {
		return;
	}

	/* 惯量标定期间独占控制权：它会自己产生 i_q_des，不走任何控制律 */
	if (controller->inertia_req && (controller->inertia_state == INERTIA_IDLE)) {
		controller->inertia_req = 0;
		controller->inertia_state = INERTIA_SETTLE;
		controller->inertia_run_code = 1;
		controller->inertia_cycles = 0;
		controller->inertia_i = 0.0f;
		controller->inertia_v_peak = 0.0f;
		controller->inertia_meas = 0.0f;
	}
	if (controller->inertia_state != INERTIA_IDLE) {
		inertia_step(controller, encoder, inv_gr);
		return;
	}

	if (controller->ctrl_mode != controller->ctrl_mode_prev) {
		motion_seed(controller, encoder, inv_gr);
		/* 让外环在下一拍就更新，不用等满一个预分频周期 */
		controller->vel_prescale_cnt = (uint16_t)(vel_pre - 1);
		controller->pos_prescale_cnt = (uint16_t)(pos_pre - 1);
	}
	controller->ctrl_mode_prev = controller->ctrl_mode;

	/* 输入整形模式变了也要重新播种：TRAP_TRAJ/POS_FILTER 的状态属于上一个模式，
	 * 带着走会从旧的设定点突然跳过去 */
	const uint8_t in_mode = input_mode_now(controller);
	if (in_mode != controller->input_mode_prev) {
		controller->pos_filter.seeded = 0;
		controller->pos_trap.planned = 0;
		controller->pos_trap.t = 0.0f;
		controller->pos_scurve.planned = 0;
		controller->input_mode_prev = in_mode;
	}

	if (controller->ctrl_mode == CTRL_IMPEDANCE) {
		/* 现有阻抗律：每拍都算，与改动前完全一致 */
		controller->p_des_local = motion_target_local_abs(controller, inv_gr);
		torque_control(controller);
		/* 位置软限位的单向门（与 CSV 同一条规则，这里作用在电流指令上）：
		 * 越过正限位只放行 i_q<=0（反向力矩 = 往回收），负限位同理。
		 * 这条分支覆盖 MIT / TORQUE(0x03) / CURRENT(0x04) / 旧协议 packed，
		 * 其中 kp=kd=0 的**纯力矩（CST）**最需要它 —— 它没有位置环，
		 * 一个持续的 t_ff 会把关节一路推出 config.p_min/p_max。
		 * MIT 的 p_des 已经被钳在限位内、弹簧本身就给反向力矩，通常不动作。 */
		float lo, hi;
		motion_pos_limits_local(controller, &lo, &hi);
		controller->i_q_des = ml_pos_dir_gate(controller->i_q_des,
		                                      controller->theta_mech_local, lo, hi);
		controller->i_q_ref = controller->i_q_des;	// 保持镜像，切模式时无扰
		controller->vel_update = 0;
		controller->pos_update = 0;
		return;
	}

	/* 分频，嵌套执行（与 ODrive 的 vel/pos prescaler 同构）：
	 * 位置环只在速度环执行的那一拍里执行，两者相位天然对齐 */
	controller->vel_update = 0;
	controller->pos_update = 0;
	if (++controller->vel_prescale_cnt >= (uint16_t)vel_pre) {
		controller->vel_prescale_cnt = 0;
		controller->vel_update = 1;
		if (++controller->pos_prescale_cnt >= (uint16_t)pos_pre) {
			controller->pos_prescale_cnt = 0;
			controller->pos_update = 1;
		}
	}

	if (controller->vel_update) {
		const float dt_v = (float)vel_pre * DT;		// 速度环周期
		const float dt_p = dt_v * (float)pos_pre;	// 位置环周期
		/* 外环用测速的**短窗口**版本（滞后小、噪声经 vel_gain 后仍可忽略），
		 * 遥测/标定用长窗口版本（低噪声）。两者都不再使用 PLL / 475 us 差分 */
		const float v_meas = encoder->velocity_fast * inv_gr;
		/* 速度限幅来自帧又受 config.v_max 约束；万一被写成 0/负（旧配置或
		 * 手误），退回 v_max，不要变成“速度指令恒为 0”把关节放空 */
		float v_lim = controller->v_limit;
		if (!(v_lim > 0.0f)) { v_lim = V_MAX; }

		if (in_mode == INPUT_MODE_INACTIVE) {
			/* 忽略输入：设定值保持不变（ODrive 的 INPUT_MODE_INACTIVE 同义）。
			 * 仍跑速度环，所以关节会稳在当前设定点上，而不是卸力 */
			controller->pos_err = 0.0f;
			controller->pos_fault_t = 0.0f;
			controller->pos_deadband_hold = 0;
		} else if ((controller->ctrl_mode == CTRL_POSITION) && controller->pos_update) {
			const float p_meas = controller->theta_mech_local;
			const float target_local = motion_target_local(controller, inv_gr);
			controller->p_des_local = target_local;
			float lo, hi;
			motion_pos_limits_local(controller, &lo, &hi);

			/* 界外冻结：切到 CSP 时实测位置已经在限位外的话，p_des 会被钳到边界，
			 * 追它就等于"强制把关节拉回限位"。冻结期间只做零速保持；主站给出
			 * 新目标（p_des 变化）或关节自己回到界内，就恢复正常跟踪。 */
			int holding = controller->pos_hold;
			if (holding) {
				const int target_changed = controller->p_target_from_counts
					? (controller->p_target_counts != controller->pos_hold_target_counts)
					: (controller->p_des != controller->pos_hold_des_abs);
				if (target_changed || !ml_pos_outside(p_meas, lo, hi)) {
					holding = 0;
					controller->pos_trap.planned = 0;		/* 恢复时从当前位置重新起步 */
					controller->pos_scurve.planned = 0;
					controller->pos_filter.seeded = 0;
					/* 冻结期间帧间差分可能已经攒出一个很大的前馈，别带到恢复的第一拍 */
					controller->pos_ff = 0.0f;
					controller->pos_ff_last = controller->p_des;
					controller->pos_ff_cycle = controller->loop_count;
				}
			}
			controller->pos_hold = (uint8_t)holding;

			if (holding) {
				/* 不追 p_des、也不跑轨迹/滤波：原地零速保持。
				 * 冻结不是"跟随失败"，所以不参与 FAULT_POS 判定 */
				controller->pos_err = 0.0f;
				controller->pos_fault_t = 0.0f;
				controller->pos_deadband_hold = 0;
				controller->v_target = 0.0f;
			} else {
				/* 软限位：界内钳到 [P_MIN,P_MAX]；界外放宽到当前位置这一侧
				 * （目标 12、当前 15、限位 0..10 时允许 12，但不允许比 15 更外）。
				 * 规则见 motion_law.h 的 ml_pos_cmd_range() */
				float p_des = ml_pos_cmd_clamp(target_local, p_meas, lo, hi);

				/* 输入整形：POS_FILTER / TRAP_TRAJ 给出自己的 (位置, 速度) 设定，
				 * 速度同时作为位置环前馈取代帧间差分的 pos_ff（两者叠加会过冲） */
				float p_track = p_des;
				float v_ff = controller->pos_ff;
				if (in_mode == INPUT_MODE_TRAP_TRAJ) {
					if (!controller->pos_trap.planned) {
						ml_trap_reset(&controller->pos_trap, p_meas, 0.0f);
					}
					/* 轨迹用自己的一组限值：只配了 trap_* 就完全不碰通用的 v_max /
					 * accel_limit，可以"轨迹慢速爬 + 手动高速点动"共存。
					 * 三项都默认 0 ⇒ 退回通用值，行为与改动前一致。
					 * CANopen 的 PP 通过 controller->pp_* 提供 0x6081/0x6083/0x6084，
					 * 同样只在 >0 时覆盖。 */
					const float trap_v = ml_limit_or(controller->pp_vel_limit,
					                                 ml_trap_vel(TRAP_VEL_LIMIT, v_lim));
					const float trap_a = ml_limit_or(controller->pp_accel_limit,
					                                 ml_limit_or(TRAP_ACCEL_LIMIT, ACCEL_LIMIT));
					const float trap_d = ml_limit_or(controller->pp_decel_limit,
					                                 ml_limit_or(TRAP_DECEL_LIMIT, DECEL_LIMIT));
					/* 目标变化/原点平移后从上一拍的实际规划输出续接，而不是
					 * 从新目标本身起步（否则 dx=0，轨迹会直接跳到目标）。 */
					if (controller->pos_trap.planned) {
						ml_trap_eval(&controller->pos_trap, controller->pos_trap.t,
						             &p_track, &v_ff, NULL);
					} else {
						p_track = p_meas;
						v_ff = 0.0f;
					}
					(void)ml_trap_step(&controller->pos_trap, dt_p, p_des,
					                   trap_v, trap_a, trap_d,
					                   &p_track, &v_ff);
				} else if (in_mode == INPUT_MODE_POS_FILTER) {
					if (!controller->pos_filter.seeded) {
						ml_posf_reset(&controller->pos_filter, p_meas, 0.0f);
					}
					ml_posf_step(&controller->pos_filter, p_des, 0.0f, INPUT_BW, dt_p,
					             &p_track, &v_ff);
				} else if (in_mode == INPUT_MODE_SCURVE) {
					/* 与 TRAP_TRAJ 共用 trap_* 限值，另加 config.trap_jerk_limit；
					 * 第一次进入/改模式时从实测位置起步。 */
					const float sc_v = ml_limit_or(controller->pp_vel_limit,
					                               ml_trap_vel(TRAP_VEL_LIMIT, v_lim));
					const float sc_a = ml_limit_or(controller->pp_accel_limit,
					                               ml_limit_or(TRAP_ACCEL_LIMIT, ACCEL_LIMIT));
					const float sc_d = ml_limit_or(controller->pp_decel_limit,
					                               ml_limit_or(TRAP_DECEL_LIMIT, DECEL_LIMIT));
					const float sc_j = ml_limit_or(TRAP_JERK_LIMIT,
					                               ML_SCURVE_JERK_DEFAULT);
					if (!controller->pos_scurve.planned) {
						ml_scurve_reset(&controller->pos_scurve, p_meas, 0.0f);
					}
					(void)ml_scurve_step(&controller->pos_scurve, dt_p, p_des,
					                     sc_v, sc_a, sc_d, sc_j, &p_track, &v_ff);
				}

				float pos_err = p_track - p_meas;
				float v_cmd;
				const float db = POS_DEADBAND;
				if (db > 0.0f) {
					uint8_t dead_hold = controller->pos_deadband_hold;
					if (dead_hold) {
						/* 误差超过 2× 死区或有新的位置前馈时恢复跟踪 */
						if (fabsf(pos_err) > 2.0f * db
						    || fabsf(v_ff) > POS_DEADBAND_VFF_MAX) {
							dead_hold = 0;
						}
					} else if (fabsf(pos_err) < db
					           && fabsf(v_ff) < POS_DEADBAND_VFF_MAX
					           && fabsf(v_meas) < POS_DEADBAND_VMEAS_MAX) {
						/* 到位且基本停稳：进入死区保持，位置环输出清零。
						 * 解除条件是 2× 死区的迟滞，避免在边界上来回切。 */
						dead_hold = 1;
					}
					controller->pos_deadband_hold = dead_hold;
					if (dead_hold) {
						v_cmd = 0.0f;
					} else {
						v_cmd = ml_pos_p(POS_GAIN, POS_FF_GAIN, pos_err, v_ff);
					}
				} else {
					controller->pos_deadband_hold = 0;
					v_cmd = ml_pos_p(POS_GAIN, POS_FF_GAIN, pos_err, v_ff);
				}

				controller->pos_err = pos_err;
				if (controller->pos_deadband_hold) { controller->pos_fault_t = 0.0f; }
				/* config.enable_vel_limit 关掉时不再夹取（帧内的 vel_limit 也不生效） */
				controller->v_target = VEL_LIMIT_EN ? ml_clampf(v_cmd, -v_lim, v_lim) : v_cmd;

				/* 被速度限幅 = 正在按上限追赶，这时误差大是正常的；
				 * 只有“没饱和却一直追不上”才当成跟随故障 */
				if (ml_pos_fault(POS_ERROR_FAULT, &controller->pos_fault_t, pos_err,
				                 VEL_LIMIT_EN && (v_cmd != controller->v_target), dt_p)) {
					controller->fault |= FAULT_POS;
				}
			}
		} else if (controller->ctrl_mode == CTRL_VELOCITY) {
			controller->pos_err = 0.0f;
			controller->pos_fault_t = 0.0f;
			controller->pos_deadband_hold = 0;
			controller->v_target = VEL_LIMIT_EN
			                       ? ml_clampf(controller->v_des, V_MIN, V_MAX)
			                       : controller->v_des;
		}

		/* 速度设定值整形：只有 VEL_RAMP 走斜率限制。PASSTHROUGH / MIT 直通，
		 * POS_FILTER / TRAP_TRAJ 的平滑已经由轨迹给出（位置环输出就是速度指令） */
		if (in_mode != INPUT_MODE_INACTIVE) {
			/* config.vel_ramp_rate > 0 时加速与减速都用它（ODrive 的 vel_ramp_rate
			 * 就是对称速率）；= 0（默认）时用 accel_limit / decel_limit */
			controller->v_setpoint = (in_mode == INPUT_MODE_VEL_RAMP)
			                         ? ml_slew2(controller->v_setpoint, controller->v_target,
			                                    ml_limit_or(controller->pv_ramp_rate,
			                                                ml_limit_or(VEL_RAMP_RATE, ACCEL_LIMIT)),
			                                    ml_limit_or(controller->pv_ramp_rate,
			                                                ml_limit_or(VEL_RAMP_RATE, DECEL_LIMIT)), dt_v)
			                         : controller->v_target;
		}
		/* 位置软限位的**单向速度门**：越过正限位只放行回转（v<=0），负限位同理。
		 * CSV 没有位置目标，`p_des` 的钳位管不到它，靠这一条把行程封住；
		 * CSP 的位置环本来就会被目标钳位拉回来，这里一般不动。
		 * 用实测位置判方向，并且就地夹住 v_setpoint（= 斜坡状态），
		 * 这样限位解除时不会从旧的正向设定值突然冲出去。 */
		{
			float lo, hi;
			motion_pos_limits_local(controller, &lo, &hi);
			controller->v_setpoint = ml_pos_dir_gate(controller->v_setpoint,
			                                         controller->theta_mech_local, lo, hi);
		}

		controller->vel_err = controller->v_setpoint - v_meas;
		{
			/* 测速窗口在低速时被迫变长（见 position_sensor.c），滞后会吃掉相位
			 * 余量，所以按滞后把速度环整体降压（kp 与 ki 同比例，零点位置不变）。
			 * 高速时窗口只有 0.5~1 ms，缩放系数为 1，行为与原来一致。
			 * 摩擦前馈走 ml_vel_pi_ff 的前馈口，参与限幅判断 */
			float vg = VEL_GAIN;
			float vig = VEL_INTEGRATOR_GAIN;
			if (VEL_SCHED_EN) {
				const float gs = ml_lag_gain_scale(OMEGA_C, encoder->vel_fast_lag);
				vg *= gs;
				vig *= gs;
			}
			const float i_ff = ml_friction_ff(FRIC_COULOMB, FRIC_VISCOUS, FRIC_EPS,
			                                  controller->v_setpoint);
			/* 帧里的 cur_limit 是**物理**电流上限；MTPA 下"SPM 等价 i_q"域还能多出
			 * g 倍（同电流、更多转矩），所以限幅乘 mtpa_iq_scale()。再用 i_q_peak
			 * 兜住 —— cur_limit 是按 I_MAX 钳的，温度降流后可能大于实际上限。
			 * MTPA 未激活时 g=1 且 i_q_peak == i_max，行为与改动前逐位一致。实际 |I|
			 * 仍由 commutate() 的 limit_norm 按物理 i_max 收口 */
			float i_lim = controller->i_cmd_max*mtpa_iq_scale();
			if(i_lim > controller->i_q_peak){ i_lim = controller->i_q_peak; }
			controller->i_q_ref = ml_vel_pi_ff(vg, vig, i_lim,
			                                   &controller->vel_integ,
			                                   controller->v_setpoint, v_meas,
			                                   i_ff, dt_v);
		}
		/* 推荐阈值随 pos_gain / inertia / i_max 变，跟着算一次（十几条浮点运算） */
		update_pos_fault_suggest(controller);
	}

	/* field_weaken() 每拍都会就地改写 i_q_des（i_q_des += fw_int）。分频等待
	 * 期间必须从外环保持值重新赋值，否则它会一拍接一拍地累加下去 */
	controller->i_q_des = controller->i_q_ref;
	controller->i_d_des = 0.0f;
}

/* 低速 dither：DITHER_V_MIN < |v_setpoint| < DITHER_V_MAX 时在 q 轴电流上叠一个高频正弦。
 * 目的不是"让速度更准"，而是把静摩擦/Stribeck 负阻尼造成 stick-slip 的接触面
 * 一直保持在动摩擦区（见 user_config.h 的 DITHER_* 注释）。幅值不参与速度环的
 * 限幅判断，但会在 commutate() 里被 i_max 一起钳住。 */
void motion_dither(ControllerStruct *controller)
{
	const float amp = DITHER_AMP;
	if (!(amp > 0.0f)) { return; }
	if (!(DITHER_FREQ > 1.0f)) { return; }
	/* 只在外环（CSV/CSP）里注入：阻抗/MIT 模式的 v_setpoint 不是"运动指令" */
	if (controller->ctrl_mode == CTRL_IMPEDANCE) { return; }
	const float v = controller->v_setpoint;
	const float va = (v > 0.0f) ? v : -v;
	if (!(va > DITHER_V_MIN) || (va > DITHER_V_MAX)) {
		controller->dither_phase = 0;
		return;
	}
	/* 相位累加器：f·2^32/40000 每拍。频率限在 [10, 5000] Hz */
	float f = DITHER_FREQ;
	if (f < 10.0f) { f = 10.0f; }
	if (f > 5000.0f) { f = 5000.0f; }
	controller->dither_phase += (uint32_t)(f * (4294967296.0f / 40000.0f));
	float s, c;
	sincos_lut((float)(controller->dither_phase >> 8) * (TWO_PI_F / 16777216.0f), &s, &c);
	controller->i_q_des += amp * s;
}
