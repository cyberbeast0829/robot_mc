/*
 * stall_law.h
 *
 * 堵转 / 卡死判据（纯数学，不包含任何固件头文件，host 可测）。
 *
 * 三个与门，连续满足 debounce 秒才判定：
 *   CMD  |v_ref|            > v_min
 *   ERR  |v_ref - v_fb|     > max(err_frac*|v_ref|, err_min)
 *   CUR  |i_meas|           > i_frac*i_lim
 *
 * v_ref/v_fb 是输出轴速度（rad/s），i_meas 是实测电流幅值 |I|（A），i_lim 是当前
 * 帧/配置给出的电流上限。ERR 的相对项允许高速段的正常跟随滞后，绝对项
 * err_min 必须高于测速噪声；CUR 防止把"低速顶着摩擦慢慢走"当成堵转。
 */
#ifndef INC_STALL_LAW_H_
#define INC_STALL_LAW_H_

#include <math.h>
#include <stdint.h>

/* ml_stall_t.flags 的位（同时是 telemetry.stall_flags） */
#define ML_STALL_CMD	(1u << 0)
#define ML_STALL_ERR	(1u << 1)
#define ML_STALL_CUR	(1u << 2)

typedef struct{
	float t;			/* 连续满足判据的时间（s） */
	uint8_t flags;		/* 最近一拍的三个与门 */
} ml_stall_t;

typedef struct{
	float v_ref, v_fb;					/* 输出轴速度参考 / 反馈 rad/s */
	float i_meas, i_lim;				/* 实测 / 上限电流 A */
	float v_min, err_frac, err_min, i_frac;
	float debounce;						/* s */
	uint8_t enabled;
} ml_stall_args;

static inline void ml_stall_reset(ml_stall_t *s)
{
	s->t = 0.0f;
	s->flags = 0;
}

/* 返回 1 = 应锁存堵转故障。dt 是本次调用的时间步（s）。 */
static inline int ml_stall_step(const ml_stall_args *a, ml_stall_t *s, float dt)
{
	float vr, err, lim;

	if (!a->enabled || !(dt > 0.0f) || !isfinite(dt)
	    || !isfinite(a->v_ref) || !isfinite(a->v_fb)
	    || !isfinite(a->i_meas) || !isfinite(a->i_lim)) {
		ml_stall_reset(s);
		return 0;
	}
	/* 主循环被 flash/打印拖慢时不要把一整段都算成"满足判据" */
	if (dt > 0.1f) { dt = 0.1f; }

	vr = fabsf(a->v_ref);
	s->flags = 0;
	if (vr > a->v_min) { s->flags |= ML_STALL_CMD; }

	err = fabsf(a->v_ref - a->v_fb);
	lim = a->err_frac*vr;
	if (lim < a->err_min) { lim = a->err_min; }
	if (err > lim) { s->flags |= ML_STALL_ERR; }

	if ((a->i_lim > 0.0f) && (fabsf(a->i_meas) > a->i_frac*a->i_lim)) {
		s->flags |= ML_STALL_CUR;
	}

	if (s->flags != (ML_STALL_CMD | ML_STALL_ERR | ML_STALL_CUR)) {
		s->t = 0.0f;
		return 0;
	}
	s->t += dt;
	if (s->t > a->debounce) {
		/* 封顶：继续满足也只报一次，不要让计时器无限增长 */
		s->t = a->debounce + 1.0f;
		return 1;
	}
	return 0;
}

#endif /* INC_STALL_LAW_H_ */
