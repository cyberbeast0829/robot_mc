/*
 * overload_law.h
 *
 * 绕组一阶热模型（I²t 等价，IEC 60255-149 热复现形式）。纯数学，不包含固件头文件，
 * host 可测。
 *
 * 状态 q 是"热当量电流平方"（A²）：
 *
 *     τ · dq/dt = I² − q
 *     h = q / I_c²          // 0..1，热容量占用率
 *
 * 跳闸 h ≥ 1；恒定电流 I > I_c 从冷态开始的跳闸时间 t = τ·ln(S/(S−1))，
 * S = (I/I_c)²（热态把 S 换成 S−S_b）。I = I_c 时 t → ∞，即连续额定值可长期运行。
 */
#ifndef INC_OVERLOAD_LAW_H_
#define INC_OVERLOAD_LAW_H_

#include <math.h>
#include <stdint.h>

/* ml_overload_t.flags / ml_overload_step() 返回值（同时是 telemetry.overload_state） */
#define ML_OL_ACTIVE	(1u << 0)	/* 模型已配置并在运行 */
#define ML_OL_WARN		(1u << 1)	/* h ≥ warn（带 5% 回差） */
#define ML_OL_FOLD		(1u << 2)	/* 热限流已低于 i_max */
#define ML_OL_TRIP		(1u << 3)	/* h ≥ 1，应锁存故障 */
#define ML_OL_INVALID	(1u << 4)	/* 输入非有限，q 冻结（不 fail-open） */

typedef struct{
	float q;			/* 热状态 A² */
	uint8_t flags;		/* 上一拍的 ACTIVE/WARN/FOLD/TRIP/INVALID */
} ml_overload_t;

typedef struct{
	float i;			/* 实测电流幅值 |I|（A） */
	float i_cont;		/* 热极限电流 I_c（A） */
	float tau;			/* 加热时间常数（s） */
	float cool_tau;		/* 停机冷却常数（s），0 = 沿用 tau */
	float warn;			/* 预警阈值（0..1） */
	float foldback;		/* h=1 时的电流上限 / i_cont；0 = 关闭 */
	float i_max;		/* 当前瞬时电流上限（A） */
	uint8_t enabled;	/* 总开关 */
} ml_overload_args;

static inline void ml_overload_reset(ml_overload_t *s)
{
	s->q = 0.0f;
	s->flags = 0;
}

static inline float ml_overload_h(const ml_overload_t *s, float i_cont)
{
	float h;

	if (!(i_cont > 0.0f) || !isfinite(i_cont)) { return 0.0f; }
	h = s->q/(i_cont*i_cont);
	return isfinite(h) ? h : 0.0f;
}

/* 热限流上限：h=warn 起从 i_max 线性压到 h=1 的 foldback·I_c。关闭时返回 i_max。 */
static inline float ml_overload_cap(const ml_overload_args *a, const ml_overload_t *s)
{
	float h, w, x, end;

	if (!a->enabled || !(a->i_cont > 0.0f) || !(a->tau > 0.0f)
	    || !(a->foldback > 0.0f)) {
		return a->i_max;
	}
	w = a->warn;
	if (!isfinite(w)) { w = 0.8f; }
	if (w < 0.0f) { w = 0.0f; }
	if (w > 0.99f) { w = 0.99f; }

	h = ml_overload_h(s, a->i_cont);
	if (!(h > w)) { return a->i_max; }

	x = (h - w)/(1.0f - w);
	if (x > 1.0f) { x = 1.0f; }
	end = a->foldback*a->i_cont;
	if (end > a->i_max) { end = a->i_max; }
	return a->i_max + (end - a->i_max)*x;
}

/*
 * 推进一个时间步。返回本拍的 flags 位（ACTIVE 表示模型已配置）。
 * 只要 I_c/tau 有效就积分（总开关关闭时也继续冷却，重新打开才有真实热状态）；
 * enabled=0 时只抑制 WARN/FOLD/TRIP 动作。
 * 用隐式 Euler（alpha = dt/(tau+dt)），任意 dt/tau 都稳定；显式 Euler 在
 * tau 很小或主循环被拖慢时会振荡。
 * 非有限输入时冻结 q 并置 INVALID —— 复位 q 会让保护静默消失，是 fail-open。
 */
static inline uint8_t ml_overload_step(const ml_overload_args *a, ml_overload_t *s, float dt)
{
	float h, ic2, tau, dq, cap, warn_off, w;

	if (!(a->i_cont > 0.0f) || !(a->tau > 0.0f)
	    || !isfinite(a->i_cont) || !isfinite(a->tau) || !isfinite(a->warn)
	    || !isfinite(a->foldback) || !isfinite(a->i_max)) {
		s->flags = 0;
		return 0;
	}
	s->flags |= ML_OL_ACTIVE;

	if (!(dt > 0.0f) || !isfinite(dt) || !isfinite(a->i)) {
		s->flags |= ML_OL_INVALID;
		return s->flags;
	}
	s->flags &= (uint8_t)~ML_OL_INVALID;

	/* 主循环被打印/擦 flash 拖慢时不要把一整段都当成高电流 */
	if (dt > 0.1f) { dt = 0.1f; }

	tau = a->tau;
	if ((a->cool_tau > 0.0f) && isfinite(a->cool_tau) && (a->i < 0.05f*a->i_cont)) {
		tau = a->cool_tau;
	}

	dq = (dt/(tau + dt))*(a->i*a->i - s->q);
	s->q += dq;
	if (!isfinite(s->q) || (s->q < 0.0f)) { s->q = 0.0f; }

	ic2 = a->i_cont*a->i_cont;
	if (s->q > 16.0f*ic2) { s->q = 16.0f*ic2; }
	h = s->q/ic2;

	if (!a->enabled) {
		s->flags &= (uint8_t)~(ML_OL_WARN | ML_OL_FOLD | ML_OL_TRIP);
		return s->flags;
	}

	w = a->warn;
	if (w < 0.0f) { w = 0.0f; }
	if (w > 0.99f) { w = 0.99f; }
	warn_off = (w > 0.05f) ? (w - 0.05f) : 0.0f;
	if (h >= w) {
		s->flags |= ML_OL_WARN;
	}
	else if (h < warn_off) {
		s->flags &= (uint8_t)~ML_OL_WARN;
	}

	cap = ml_overload_cap(a, s);
	if (cap < a->i_max) { s->flags |= ML_OL_FOLD; }
	else { s->flags &= (uint8_t)~ML_OL_FOLD; }

	if (h >= 1.0f) { s->flags |= ML_OL_TRIP; }
	else { s->flags &= (uint8_t)~ML_OL_TRIP; }

	return s->flags;
}

#endif /* INC_OVERLOAD_LAW_H_ */
