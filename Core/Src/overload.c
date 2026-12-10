#include <math.h>
#include "overload.h"
#include "overload_law.h"
#include "structs.h"
#include "foc.h"
#include "user_config.h"
#include "hw_config.h"

/* 判据更新周期（控制拍数，40 = 1 ms）；与 stall/thermistor 同一做法 */
#define OVERLOAD_POLL_TICKS	40u

static ml_overload_t det;
static uint32_t prev_loop;
static uint8_t have_prev;
static uint8_t warn_event;
static float trip_i, trip_h;

static float overload_i_meas(void)
{
	if (!controller.gate_drive_enabled) { return 0.0f; }
	return sqrtf(controller.i_d_filt*controller.i_d_filt
	             + controller.i_q_filt*controller.i_q_filt);
}

uint8_t overload_state(void)
{
	uint8_t st = det.flags;
	if (!OVERLOAD_EN) { st &= (uint8_t)~ML_OL_ACTIVE; }
	return st;
}

float overload_h(void)
{
	float h;
	/* 关闭总开关时也要报告真实热状态：q 一直在积分/冷却，
	 * 藏成 0 会让人以为"刚跳闸的电机是冷的"（台架踩过） */
	if (!(OVERLOAD_CURRENT > 0.0f)) { return 0.0f; }
	h = ml_overload_h(&det, OVERLOAD_CURRENT);
	return (h > 1.0f) ? 1.0f : h;
}

float overload_cap(void) { return controller.i_overload_cap; }

uint8_t overload_take_warn_event(void)
{
	uint8_t e = warn_event;
	warn_event = 0;
	return e;
}

float overload_trip_i(void) { return trip_i; }
float overload_trip_h(void) { return trip_h; }

void overload_poll(void)
{
	uint32_t now = (uint32_t)controller.loop_count;
	uint32_t dticks;
	ml_overload_args a;
	uint8_t prev_flags, ev;
	float cap;

	if (!have_prev) {
		prev_loop = now;
		have_prev = 1;
		return;
	}
	/* 主循环空转时远快于 1 kHz：按控制拍数节流，保证 dt 不为 0 */
	dticks = now - prev_loop;
	if (dticks < OVERLOAD_POLL_TICKS) { return; }
	prev_loop = now;

	a.i = overload_i_meas();
	a.i_cont = OVERLOAD_CURRENT;
	a.tau = OVERLOAD_TAU;
	a.cool_tau = OVERLOAD_COOL_TAU;
	a.warn = OVERLOAD_WARN;
	a.foldback = OVERLOAD_FOLDBACK;
	a.i_max = controller.i_lim_base;
	if (!isfinite(a.i_max) || (a.i_max < 0.0f)) { a.i_max = I_MAX; }
	a.enabled = (uint8_t)((OVERLOAD_EN != 0) ? 1 : 0);

	prev_flags = det.flags;
	ev = ml_overload_step(&a, &det, (float)dticks*DT);
	if (!OVERLOAD_EN) { warn_event = 0; }
	else if ((ev & ML_OL_WARN) && !(prev_flags & ML_OL_WARN)) { warn_event = 1; }

	cap = ml_overload_cap(&a, &det);
	if (!isfinite(cap) || (cap < 0.0f)) { cap = 0.0f; }
	/* 总开关关闭时保持恒 I_MAX：commutate() 里的分支也不会读它 */
	controller.i_overload_cap = OVERLOAD_EN ? cap : I_MAX;

	if ((ev & ML_OL_TRIP) && controller.gate_drive_enabled) {
		uint32_t primask = __get_PRIMASK();
		trip_i = a.i;
		trip_h = ml_overload_h(&det, OVERLOAD_CURRENT);
		/* 故障字也由 40 kHz 中断 OR（OC/OV/ESTOP），主循环写要进临界区 */
		__disable_irq();
		controller.fault |= FAULT_OVERLOAD;
		if (!primask) { __enable_irq(); }
	}
}
