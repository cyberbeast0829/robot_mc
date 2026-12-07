#include <math.h>
#include "stall.h"
#include "stall_law.h"
#include "structs.h"
#include "foc.h"
#include "user_config.h"
#include "hw_config.h"
#include "cogging.h"
#include "scope.h"

/* 判据的更新周期（控制拍数，40 = 1 ms）。主循环空转时远快于 1 kHz，
 * 不做节流的话 dt 会频繁为 0，把去抖计时清掉 */
#define STALL_POLL_TICKS	40u

static ml_stall_t det;
static uint32_t prev_loop;
static uint8_t have_prev;
static volatile uint8_t reset_req;		/* 中断里可能调用 stall_reset()，主循环消费 */
static float trip_v_ref, trip_v_fb;

void stall_reset(void)
{
	reset_req = 1;
}

float stall_timer_s(void)
{
	float lim = (float)STALL_TIME_MS / 1000.0f;
	return (det.t > lim) ? lim : det.t;
}
uint8_t stall_flags(void) { return det.flags; }
float stall_trip_v_ref(void) { return trip_v_ref; }
float stall_trip_v_fb(void) { return trip_v_fb; }

static int stall_armed(void)
{
	uint8_t ss;

	if (!STALL_EN || !PRE_CALIBRATED) { return 0; }
	if (state.state != MOTOR_MODE) { return 0; }
	if (!controller.gate_drive_enabled) { return 0; }
	if (controller.pos_hold) { return 0; }
	if (controller.inertia_state != INERTIA_IDLE) { return 0; }
	if (cogging_cal.state != COG_CAL_IDLE) { return 0; }
	ss = scope_state();
	if ((ss == SCOPE_ST_PREROLL) || (ss == SCOPE_ST_RUN)) { return 0; }
	if ((controller.ctrl_mode == CTRL_IMPEDANCE) && !STALL_IMP_EN) { return 0; }
	return 1;
}

void stall_poll(void)
{
	uint32_t now = (uint32_t)controller.loop_count;
	uint32_t dticks;
	ml_stall_args a;
	float gr = GR;

	if (!have_prev) {
		prev_loop = now;
		have_prev = 1;
		return;
	}
	/* 主循环空转时会远快于 1 kHz：按控制拍数节流，保证 dt 不为 0
	 * （dt == 0 会被判据当成无效输入而清计时） */
	dticks = now - prev_loop;
	if (dticks < STALL_POLL_TICKS) { return; }
	prev_loop = now;

	if (reset_req) {
		reset_req = 0;
		ml_stall_reset(&det);
	}

	a.v_ref = (controller.ctrl_mode == CTRL_IMPEDANCE) ? controller.v_des
	                                                   : controller.v_setpoint;
	a.v_fb = (gr > 0.0f) ? comm_encoder.velocity_fast/gr : 0.0f;
	/* 电流用幅值：MTPA/弱磁会把电流分到 Id，只看 Iq 会在强凸极电机上漏判 */
	a.i_meas = sqrtf(controller.i_d_filt*controller.i_d_filt
	                 + controller.i_q_filt*controller.i_q_filt);
	a.i_lim = (controller.i_cmd_max > 0.0f) ? controller.i_cmd_max : I_MAX;
	a.v_min = STALL_V_MIN;
	a.err_frac = STALL_ERR_FRAC;
	a.err_min = STALL_ERR_MIN;
	a.i_frac = STALL_I_FRAC;
	a.debounce = (float)STALL_TIME_MS / 1000.0f;
	a.enabled = (uint8_t)stall_armed();

	if (a.enabled) {
		float dt = (float)dticks*DT;
		if (ml_stall_step(&a, &det, dt)) {
			uint32_t primask = __get_PRIMASK();
			trip_v_ref = a.v_ref;
			trip_v_fb = a.v_fb;
			/* 故障字也由 40 kHz 中断 OR（OC/OV/ESTOP），主循环写要进临界区 */
			__disable_irq();
			controller.fault |= FAULT_STALL;
			if (!primask) { __enable_irq(); }
		}
	} else {
		ml_stall_reset(&det);
	}
}
