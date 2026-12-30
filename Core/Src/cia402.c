/*
 * cia402.c
 *
 * CiA 402 drive profile: state machine, operating modes and produced values.
 *
 * Runs at 1 kHz from the commutation interrupt (canopen_tick_1ms) and once
 * more right after a SYNC batch, so a synchronous target reaches the control
 * loop in the same cycle. Both call sites are interrupt context: no printf,
 * no flash, no blocking.
 *
 * Key invariant: OPERATION_ENABLED <=> state.state == MOTOR_MODE. Entering the
 * state requests MOTOR_MODE, every other state requests MENU_MODE (gate drive
 * off). A latched controller.fault forces Fault Reaction -> Fault regardless
 * of the controlword.
 *
 * Units (see canopen/od.json):
 *   0x6064 / 0x607A   1 LSB = 2*pi / CANOPEN_POS_UNITS on the output shaft
 *   0x606C / 0x60FF   same unit per second
 *   0x6071 / 0x6077   per mille of 0x6076 motor rated torque (output side)
 *   0x6073 / 0x6078   per mille of 0x6075 rated current
 */

#include "cia402.h"

#include <math.h>

#include "OD.h"
#include "canopen_glue.h"
#include "cia402_law.h"
#include "foc.h"
#include "fsm.h"
#include "hw_config.h"
#include "math_ops.h"
#include "motion_law.h"
#include "position_law.h"
#include "structs.h"
#include "user_config.h"

/* ---- local aliases ------------------------------------------------------ */

typedef cia402_state_t ciastate_t;

#define ST_NOT_READY            CIA402_ST_NOT_READY
#define ST_SWITCH_ON_DISABLED   CIA402_ST_SWITCH_ON_DISABLED
#define ST_READY_TO_SWITCH_ON   CIA402_ST_READY_TO_SWITCH_ON
#define ST_SWITCHED_ON          CIA402_ST_SWITCHED_ON
#define ST_OPERATION_ENABLED    CIA402_ST_OPERATION_ENABLED
#define ST_QUICK_STOP_ACTIVE    CIA402_ST_QUICK_STOP_ACTIVE
#define ST_FAULT_REACTION       CIA402_ST_FAULT_REACTION
#define ST_FAULT                CIA402_ST_FAULT

#define CW_FAULT_RESET          CIA402_CW_FAULT_RESET
#define CW_HALT                 CIA402_CW_HALT

#define MODE_PP     1
#define MODE_PV     3
#define MODE_CSP    8
#define MODE_CSV    9
#define MODE_CST    10

#define CIA402_UNIT_FALLBACK    65536.0f
#define CIA402_VEL_STILL        0.05f     /* output rad/s */
#define CIA402_STOP_TIMEOUT_MS  2000u
#define CIA402_FAULT_DELAY_MS   2u

static ciastate_t cstate;
static uint16_t cw_prev;
static uint16_t reaction_ms;
static uint8_t fault_reported;
static uint8_t reset_pending;

/* stop ramp (options 1/2/5/6/7) */
static uint8_t stop_busy;
static ciastate_t stop_next;
static uint32_t stop_ms;
static float stop_decel;

static int8_t mode_active;

/* profile position handshake */
static uint8_t pp_prev_bit4;
static uint8_t pp_ack;
static uint8_t pp_moving;
static int64_t pp_target_counts;
static uint16_t pp_settle_ms;

/* target-reached debounce (velocity modes) */
static uint16_t vel_in_window_ms;

/* 命令租约计时（毫秒）：超过 config.can_timeout 认为主站掉线 */
static uint16_t lease_ms;

/* time base: cia402_rt() runs once per millisecond and once more after a SYNC
 * batch, which may land in the same control cycle.  Every timer therefore
 * advances by the measured elapsed time, so a second call inside one cycle is
 * a no-op instead of a double step. */
static uint32_t rt_last_cycle;
static uint32_t rt_dt_ms;

/* CSP frame-to-frame feedforward */
static int64_t csp_prev_target;
static int32_t csp_prev_cycle;
static uint8_t csp_seeded;

/* ------------------------------------------------------------------ units */

/* Cached once per cia402_rt() call: every position/velocity conversion is a
 * single multiply, which keeps the 1 kHz tick inside its ISR budget. */
static float s_rad_per_user = 1.0f;
static float s_user_per_rad = 1.0f;

static void update_unit_scale(void)
{
    float u = CANOPEN_POS_UNITS;
    if (!(u > 0.0f)) {
        u = CIA402_UNIT_FALLBACK;
    }
    s_rad_per_user = TWO_PI_F / u;
    s_user_per_rad = u / TWO_PI_F;
}

static float inv_gear(void)
{
    float g = GR;
    return (g > 0.0f) ? (1.0f / g) : 1.0f;
}

static double pos_units_d(void)
{
    float u = CANOPEN_POS_UNITS;
    if (!(u > 0.0f)) { u = CIA402_UNIT_FALLBACK; }
    return (double)u;
}

static double pos_gr_d(void)
{
    float g = GR;
    return (g > 0.0f) ? (double)g : 1.0;
}

static int64_t user_to_counts64(int64_t user)
{
    return pl_user_to_counts(user, pos_gr_d(), pos_units_d(), ENC_CPR);
}

static int32_t sat_i32(int64_t v)
{
    if (v > 2147483520LL) { return 2147483520; }
    if (v < -2147483520LL) { return -2147483520; }
    return (int32_t)v;
}

static int32_t counts_to_user_i32(int64_t counts)
{
    return sat_i32(pl_counts_to_user_round(counts, pos_gr_d(), pos_units_d(), ENC_CPR));
}

static double counts_to_out_rad_d(int64_t counts)
{
    return pl_counts_to_out_rad_d(counts, ENC_CPR, 1.0 / pos_gr_d());
}

/* Effective software limits in motor counts (config P_MIN/P_MAX + 0x607D).
 * Returns 1 when at least one limit set is active, 0 = unrestricted. */
static int pos_limits_counts(int64_t *lo, int64_t *hi)
{
    int active = 0;
    *lo = INT64_MIN;
    *hi = INT64_MAX;
    if (P_MAX > P_MIN) {
        double scale = pos_gr_d() * (double)ENC_CPR / POS_D_TWO_PI;
        *lo = pl_round_i64((double)P_MIN * scale);
        *hi = pl_round_i64((double)P_MAX * scale);
        active = 1;
    }
    int32_t od_min = OD_RAM.x607D_min_position_limit.min_position_limit;
    int32_t od_max = OD_RAM.x607D_min_position_limit.max_position_limit;
    if (od_max > od_min) {
        int64_t l = user_to_counts64((int64_t)od_min);
        int64_t h = user_to_counts64((int64_t)od_max);
        if (!active) {
            *lo = l;
            *hi = h;
            active = 1;
        } else {
            if (l > *lo) { *lo = l; }
            if (h < *hi) { *hi = h; }
        }
    }
    if (active && (*lo > *hi)) { active = 0; }   /* inconsistent limits -> off */
    return active;
}

/* Snapshot the 64-bit position state that the PWM ISR may update while this
 * main-loop state machine runs. */
static int64_t snapshot_pos_counts(void)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    int64_t counts = comm_encoder.count_multi;
    __set_PRIMASK(primask);
    return counts;
}

static int64_t snapshot_target_counts(uint8_t *exact)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    int64_t counts = controller.p_target_counts;
    uint8_t ex = controller.p_target_from_counts;
    __set_PRIMASK(primask);
    if (exact) { *exact = ex; }
    return counts;
}

static float user_to_rad(int32_t user)
{
    return (float)user * s_rad_per_user;
}

static int32_t rad_to_user(float rad)
{
    float v = rad * s_user_per_rad;
    if (v != v) {
        return 0;
    }
    if (v > 2147483520.0f) {
        return 2147483520;
    }
    if (v < -2147483520.0f) {
        return -2147483520;
    }
    return (int32_t)v;
}

static int32_t u32_to_i32_sat(uint32_t v)
{
    return (v > 2147483520u) ? 2147483520 : (int32_t)v;
}

static int16_t to_i16(float v)
{
    if (v != v) {
        return 0;
    }
    if (v > 32767.0f) {
        return 32767;
    }
    if (v < -32768.0f) {
        return -32768;
    }
    return (int16_t)v;
}

static uint32_t to_u32(float v)
{
    if (v != v) {
        return 0u;
    }
    if (v <= 0.0f) {
        return 0u;
    }
    if (v > 4294967000.0f) {
        return 4294967000u;
    }
    return (uint32_t)v;
}

static float rated_torque(void)
{
    float t = (float)OD_RAM.x6076_motor_rated_torque * 0.001f;
    return (t > 0.0f) ? t : 1.0f;
}

static float torque_from_permille(int16_t permille)
{
    return (float)permille * 0.001f * rated_torque();
}

static int16_t torque_permille(float torque_out)
{
    return to_i16(torque_out * 1000.0f / rated_torque());
}

static float current_limit_from_od(void)
{
    float rated_i = (float)OD_RAM.x6075_motor_rated_current * 0.001f;
    float lim = (float)OD_RAM.x6073_max_current * 0.001f * rated_i;
    if (!(lim > 0.0f) || (lim > I_MAX)) {
        lim = I_MAX;
    }
    return lim;
}

static float velocity_limit_from_od(void)
{
    float vmax = (float)OD_RAM.x607F_max_profile_velocity;
    float lim = (vmax > 0.0f) ? user_to_rad(u32_to_i32_sat(vmax)) : V_MAX;
    if (!(lim > 0.0f) || (lim > V_MAX)) {
        lim = V_MAX;
    }
    return lim;
}

/* --------------------------------------------------------- fault mapping */

static uint16_t error_code_from_fault(uint32_t fault)
{
    if (fault & FAULT_OV) {
        return 0x3210u;
    }
    if (fault & FAULT_UV) {
        return 0x3220u;
    }
    if (fault & FAULT_OC) {
        return 0x2310u;
    }
    if (fault & (FAULT_FET_OT | FAULT_MOT_OT | FAULT_OVERLOAD)) {
        return 0x4210u;
    }
    if (fault & FAULT_POS) {
        return 0x8611u;
    }
    if (fault & FAULT_STALL) {
        return 0x7121u;
    }
    if (fault & FAULT_ESTOP) {
        return 0x5000u;
    }
    return 0x1000u;
}

/* ------------------------------------------------------------- stop ramps */

static void begin_stop(ciastate_t next, float decel_rad_s2, uint8_t immediate)
{
    /* Leaving position mode: the exact target counts belong to the mode that
     * just ended and must not keep driving x6062 while ramping down. */
    controller.p_target_from_counts = 0;
    if (immediate || !(decel_rad_s2 > 0.0f)) {
        request_fsm_state(&state, MENU_MODE);
        cstate = next;
        stop_busy = 0;
        return;
    }

    stop_busy = 1;
    stop_next = next;
    stop_ms = 0;
    stop_decel = decel_rad_s2;

    /* Decelerate through the existing velocity loop + slew limiter. */
    controller.ctrl_mode = CTRL_VELOCITY;
    controller.input_mode_override = INPUT_MODE_VEL_RAMP;
    controller.pv_ramp_rate = decel_rad_s2;
    controller.v_des = 0.0f;
    controller.i_cmd_max = I_MAX;
    controller.v_limit = V_MAX;
}

static float decel_from_od(uint32_t units_per_s2)
{
    return user_to_rad(u32_to_i32_sat(units_per_s2));
}

/* --------------------------------------------------------- mode handling */

static uint8_t mode_is_supported(int8_t mode)
{
    return (mode == MODE_PP) || (mode == MODE_PV) || (mode == MODE_CSP)
           || (mode == MODE_CSV) || (mode == MODE_CST);
}

static void update_csp_feedforward(int64_t target, uint32_t elapsed_cycles, float v_lim)
{
    if (!csp_seeded) {
        csp_prev_target = target;
        csp_prev_cycle = controller.loop_count;
        csp_seeded = 1;
        controller.pos_ff = 0.0f;
        controller.pos_ff_last = (float)counts_to_out_rad_d(target);
        controller.pos_ff_cycle = controller.loop_count;
        return;
    }

    float dt = (float)elapsed_cycles * DT;
    float v_ff = 0.0f;
    if ((elapsed_cycles != 0u) && (dt < 0.05f)) {
        int64_t dcounts = target - csp_prev_target;
        double rad = pl_delta_counts_to_rad_d(dcounts, ENC_CPR) / pos_gr_d();
        v_ff = (float)(rad / (double)dt);
    }
    v_ff = fmaxf(fminf(v_ff, v_lim), -v_lim);
    controller.pos_ff = v_ff;
    controller.pos_ff_last = (float)counts_to_out_rad_d(target);
    controller.pos_ff_cycle = controller.loop_count;
    csp_prev_target = target;
    csp_prev_cycle = controller.loop_count;
}

/* Accept a new profile-position set-point on the rising edge of bit 4. */
static void pp_take_setpoint(uint16_t cw, int64_t pos_counts)
{
    uint8_t bit4 = (cw & CIA402_CW_PP_SETPOINT) ? 1u : 0u;
    if (bit4 && !pp_prev_bit4) {
        int64_t target = user_to_counts64((int64_t)OD_RAM.x607A_target_position);
        if (cw & CIA402_CW_PP_RELATIVE) {
            target += pos_counts;
        }
        pp_target_counts = target;
        pp_ack = 1;
        pp_moving = 1;
        pp_settle_ms = 0;
        /* restart the planner from the current measured position */
        controller.pos_trap.planned = 0;
        controller.pos_trap.t = 0.0f;
    }
    pp_prev_bit4 = bit4;
}

static void commit_position_target(int64_t target_counts, uint8_t exact,
                                   uint8_t set_abs_des, float abs_des)
{
    /* Motion runs in the PWM ISR; publish the 64-bit target and its validity
     * flag together so the control loop can never observe a torn value. */
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    controller.p_target_counts = target_counts;
    controller.p_target_from_counts = exact;
    if (set_abs_des) { controller.p_des = abs_des; }
    __set_PRIMASK(primask);
}

static void apply_mode(int8_t mode, uint16_t cw, uint8_t halt, int64_t pos_counts)
{
    float i_lim = current_limit_from_od();
    float v_lim = velocity_limit_from_od();

    if (mode != mode_active) {
        /* Re-seed the outer loops so a mode switch cannot inherit the previous
         * planner/filter state. */
        controller.pos_trap.planned = 0;
        controller.pos_trap.t = 0.0f;
        controller.pos_filter.seeded = 0;
        controller.pos_scurve.planned = 0;
        csp_seeded = 0;
        pp_ack = 0;
        pp_moving = 0;
        pp_prev_bit4 = (cw & CIA402_CW_PP_SETPOINT) ? 1u : 0u;
        mode_active = mode;
    }

    controller.i_cmd_max = i_lim;
    controller.v_limit = v_lim;

    float vel_offset = user_to_rad(OD_RAM.x60B1_velocity_offset);
    float tau_offset = torque_from_permille(OD_RAM.x60B2_torque_offset);

    int64_t target_counts = 0;
    uint8_t target_exact = 0;
    uint8_t set_abs_des = 0;
    float abs_des = 0.0f;

    switch (mode) {
    case MODE_CSP: {
        controller.ctrl_mode = CTRL_POSITION;
        controller.input_mode_override = INPUT_MODE_PASSTHROUGH;
        int64_t target_user = (int64_t)OD_RAM.x607A_target_position
                            + (int64_t)OD_RAM.x60B0_position_offset;
        int64_t target = user_to_counts64(target_user);
        int64_t lo, hi;
        int lim = pos_limits_counts(&lo, &hi);
        target = pl_pos_clamp_counts(target, pos_counts, lo, hi, lim);
        if (halt) {
            /* Halt in CSP: hold the measured position without a feedforward -
             * pos_out would otherwise feed the measured velocity back in. */
            target = pos_counts;
            controller.pos_ff = 0.0f;
            csp_seeded = 0;
        } else {
            update_csp_feedforward(target,
                                   (uint32_t)controller.loop_count - (uint32_t)csp_prev_cycle,
                                   v_lim);
        }
        target_counts = target;
        target_exact = 1;
        set_abs_des = 1;
        abs_des = (float)counts_to_out_rad_d(target);
        break;
    }
    case MODE_CSV: {
        controller.ctrl_mode = CTRL_VELOCITY;
        controller.input_mode_override = INPUT_MODE_PASSTHROUGH;
        float v = user_to_rad(OD_RAM.x60FF_target_velocity) + vel_offset;
        if (halt) {
            /* Halt = slow down on the profile deceleration ramp, not a step. */
            v = 0.0f;
            controller.input_mode_override = INPUT_MODE_VEL_RAMP;
            controller.pv_ramp_rate = decel_from_od(OD_RAM.x6084_profile_deceleration);
        }
        controller.v_des = fmaxf(fminf(v, v_lim), -v_lim);
        break;
    }
    case MODE_CST: {
        controller.ctrl_mode = CTRL_IMPEDANCE;
        controller.input_mode_override = INPUT_MODE_USE_CONFIG;
        controller.kp = 0.0f;
        controller.kd = 0.0f;
        controller.v_des = 0.0f;
        float t = torque_from_permille(OD_RAM.x6071_target_torque) + tau_offset;
        if (halt) {
            t = 0.0f;
        }
        controller.t_ff = t;
        set_abs_des = 1;
        abs_des = (float)counts_to_out_rad_d(pos_counts);
        break;
    }
    case MODE_PV: {
        controller.ctrl_mode = CTRL_VELOCITY;
        controller.input_mode_override = INPUT_MODE_VEL_RAMP;
        controller.pv_ramp_rate = decel_from_od(OD_RAM.x6083_profile_acceleration);
        float v = user_to_rad(OD_RAM.x60FF_target_velocity) + vel_offset;
        if (halt) {
            v = 0.0f;
        }
        controller.v_des = fmaxf(fminf(v, v_lim), -v_lim);
        break;
    }
    case MODE_PP: {
        controller.ctrl_mode = CTRL_POSITION;
        controller.input_mode_override = INPUT_MODE_TRAP_TRAJ;
        controller.pp_vel_limit = ml_trap_vel(user_to_rad(u32_to_i32_sat(OD_RAM.x6081_profile_velocity)), v_lim);
        controller.pp_accel_limit = decel_from_od(OD_RAM.x6083_profile_acceleration);
        controller.pp_decel_limit = decel_from_od(OD_RAM.x6084_profile_deceleration);

        pp_take_setpoint(cw, pos_counts);
        int64_t lo, hi;
        int lim = pos_limits_counts(&lo, &hi);
        int64_t raw = pp_ack ? pp_target_counts : pos_counts;
        target_counts = pl_pos_clamp_counts(raw, pos_counts, lo, hi, lim);
        target_exact = 1;
        set_abs_des = 1;
        abs_des = (float)counts_to_out_rad_d(target_counts);
        break;
    }
    default:
        break;
    }

    commit_position_target(target_counts, target_exact, set_abs_des, abs_des);
}

/* ----------------------------------------------------------- status word */

static int position_within_window(int64_t pos_counts, int32_t window_user)
{
    uint8_t exact = 0;
    int64_t target = snapshot_target_counts(&exact);
    if (!exact) {
        float win = user_to_rad(window_user);
        float pos_out = (float)counts_to_out_rad_d(pos_counts);
        return fabsf(controller.p_des - pos_out) <= win;
    }
    int64_t win = user_to_counts64((int64_t)window_user);
    if (win < 0) { win = -win; }
    int64_t d = target - pos_counts;
    if (d < 0) { d = -d; }
    return (d <= win);
}

static uint16_t operational_bits(int8_t mode, uint8_t halt, int64_t pos_counts, float vel_out)
{
    uint16_t bits = 0;

    switch (mode) {
    case MODE_CSP:
    case MODE_CSV:
    case MODE_CST:
        bits |= CIA402_SW_SETPOINT_ACK;
        if (mode == MODE_CSV) {
            float target = user_to_rad(OD_RAM.x60FF_target_velocity);
            float window = user_to_rad((int32_t)OD_RAM.x606D_velocity_window);
            if (fabsf(target - vel_out) <= window) {
                vel_in_window_ms = (uint16_t)(vel_in_window_ms + rt_dt_ms);
                if (vel_in_window_ms >= OD_RAM.x606E_velocity_window_time) {
                    bits |= CIA402_SW_TARGET_REACHED;
                }
            } else {
                vel_in_window_ms = 0u;
            }
        } else if (mode == MODE_CSP) {
            if (position_within_window(pos_counts,
                                       (int32_t)OD_RAM.x6067_position_window)) {
                bits |= CIA402_SW_TARGET_REACHED;
            }
        }
        break;

    case MODE_PV:
        bits |= CIA402_SW_SETPOINT_ACK;
        {
            float target = user_to_rad(OD_RAM.x60FF_target_velocity);
            float window = user_to_rad((int32_t)OD_RAM.x606D_velocity_window);
            if (fabsf(target - vel_out) <= window) {
                vel_in_window_ms = (uint16_t)(vel_in_window_ms + rt_dt_ms);
                if (vel_in_window_ms >= OD_RAM.x606E_velocity_window_time) {
                    bits |= CIA402_SW_TARGET_REACHED;
                }
            } else {
                vel_in_window_ms = 0u;
            }
        }
        break;

    case MODE_PP:
        if (pp_ack) {
            bits |= CIA402_SW_SETPOINT_ACK;
        }
        {
            uint16_t settle = OD_RAM.x6068_position_window_time;
            if (position_within_window(pos_counts,
                                       (int32_t)OD_RAM.x6067_position_window)) {
                pp_settle_ms = (uint16_t)(pp_settle_ms + rt_dt_ms);
                if (pp_settle_ms >= ((settle > 0u) ? settle : 1u)) {
                    bits |= CIA402_SW_TARGET_REACHED;
                    pp_moving = 0;
                }
            } else {
                pp_settle_ms = 0u;
            }
        }
        break;

    default:
        break;
    }

    if (halt) {
        bits |= CIA402_SW_TARGET_REACHED;
        bits &= (uint16_t)~CIA402_SW_SETPOINT_ACK;
    }
    return bits;
}

static uint16_t build_statusword(void)
{
    uint16_t sw = (uint16_t)(CIA402_SW_REMOTE | cia402_state_bits(cstate));

    /* Bit 4 is the real "power stage live" indication, not a state copy. */
    if (state.state == MOTOR_MODE) {
        sw |= CIA402_SW_VOLTAGE_ENABLED;
    }
    if (controller.otw_flag != 0) {
        sw |= CIA402_SW_WARNING;
    }
    return sw;
}

/* ------------------------------------------------------------ publishing */

static void publish_values(int64_t pos_counts, float vel_out)
{
    const float torque_out = controller.i_q_filt * controller.kt_eff * GR;
    const float rated_i = (I_MAX > 0.0f) ? I_MAX : 1.0f;

    /* 0x1001 is owned by CANopenNode's emergency module (it recomputes it from
     * its error bitfield in CO_EM_process).  Do not write it here - a second
     * writer makes the register flip between the two values.  Drive faults are
     * reported through canopen_emcy_report() and mirrored in 0x603F. */

    uint8_t exact = 0;
    int64_t target_counts = snapshot_target_counts(&exact);
    OD_RAM.x6064_position_actual_value = counts_to_user_i32(pos_counts);
    if (exact) {
        OD_RAM.x6062_position_demand_value = counts_to_user_i32(target_counts);
        OD_RAM.x60F4_following_error_actual_value =
            counts_to_user_i32(target_counts - pos_counts);
    } else {
        /* 速度/力矩模式下位置设定值没有精确计数目标，保持旧的 rad 路径。 */
        const float pos_out = (float)counts_to_out_rad_d(pos_counts);
        OD_RAM.x6062_position_demand_value = rad_to_user(controller.p_des);
        OD_RAM.x60F4_following_error_actual_value =
            rad_to_user(controller.p_des - pos_out);
    }
    OD_RAM.x606C_velocity_actual_value = rad_to_user(vel_out);
    OD_RAM.x606B_velocity_demand_value = rad_to_user(controller.v_setpoint);

    OD_RAM.x6077_torque_actual_value = torque_permille(torque_out);
    OD_RAM.x6074_torque_demand_value = torque_permille(controller.t_ff);
    OD_RAM.x6078_current_actual_value = to_i16(controller.i_q_filt * 1000.0f / rated_i);

    OD_RAM.x6079_dc_link_circuit_voltage = to_u32(controller.v_bus_filt * 1000.0f);
    OD_RAM.x200B_mos_temperature.mos_temperature = to_i16(controller.mos_temp * 10.0f);
    OD_RAM.x200B_mos_temperature.motor_temperature = to_i16(controller.mot_temp * 10.0f);
    OD_RAM.x200B_mos_temperature.bus_current = to_i16(controller.i_bus_filt * 10.0f);
    OD_RAM.x200B_mos_temperature.bus_voltage = OD_RAM.x6079_dc_link_circuit_voltage;
}

/* ------------------------------------------------------------ state machine */

static void handle_fault(uint16_t cw, float vel_out)
{
    /* A reset was requested: wait until the FSM has actually left FAULT_MODE
     * (that is what clears controller.fault), then report Switch On Disabled. */
    if (reset_pending) {
        if (controller.fault == 0u) {
            reset_pending = 0u;
            cstate = ST_SWITCH_ON_DISABLED;
            OD_RAM.x603F_error_code = 0u;
            if (fault_reported) {
                canopen_emcy_report(0u, false);
                fault_reported = 0u;
            }
        }
        return;
    }

    if ((cstate != ST_FAULT) && (cstate != ST_FAULT_REACTION)) {
        cstate = ST_FAULT_REACTION;
        reaction_ms = 0u;
        stop_busy = 0;
        OD_RAM.x603F_error_code = error_code_from_fault(controller.fault);
        canopen_emcy_report(OD_RAM.x603F_error_code, true);
        fault_reported = 1u;
        request_fsm_state(&state, MENU_MODE);
        return;
    }

    if (cstate == ST_FAULT_REACTION) {
        reaction_ms = (uint16_t)(reaction_ms + rt_dt_ms);
        if (reaction_ms >= CIA402_FAULT_DELAY_MS) {
            cstate = ST_FAULT;
        }
        return;
    }

    /* ST_FAULT: fault reset on the rising edge of bit 7. */
    if ((cw & CW_FAULT_RESET) && !(cw_prev & CW_FAULT_RESET)) {
        request_fsm_state(&state, MENU_MODE);
        reset_pending = 1u;
    }
    (void)vel_out;
}

/* 我们自己上报的 CiA 402 故障（0x5530 拒绝使能、0x8130 掉线）不会置
 * controller.fault，所以 handle_fault() 走不到这条路径：这里负责
 * Fault Reaction -> Fault 的延时推进和故障复位沿。 */
static void handle_cia_fault(uint16_t cw)
{
    if (cstate == ST_FAULT_REACTION) {
        reaction_ms = (uint16_t)(reaction_ms + rt_dt_ms);
        if (reaction_ms >= CIA402_FAULT_DELAY_MS) {
            cstate = ST_FAULT;
        }
        return;
    }

    /* ST_FAULT: bit7 上升沿复位 */
    if ((cw & CW_FAULT_RESET) && !(cw_prev & CW_FAULT_RESET)) {
        cstate = ST_SWITCH_ON_DISABLED;
        OD_RAM.x603F_error_code = 0u;
        if (fault_reported) {
            canopen_emcy_report(0u, false);
            fault_reported = 0u;
        }
    }
}

static void handle_stop_ramp(float vel_out)
{
    controller.v_des = 0.0f;
    controller.ctrl_mode = CTRL_VELOCITY;
    controller.input_mode_override = INPUT_MODE_VEL_RAMP;
    controller.pv_ramp_rate = stop_decel;
    controller.i_cmd_max = I_MAX;
    controller.v_limit = V_MAX;
    /* our own ramp must not be cut short by the command lease */
    controller.timeout = 0;

    stop_ms += rt_dt_ms;
    if ((fabsf(vel_out) < CIA402_VEL_STILL) || (stop_ms > CIA402_STOP_TIMEOUT_MS)) {
        stop_busy = 0;
        request_fsm_state(&state, MENU_MODE);
        cstate = stop_next;
    }
}

static void enter_operation_enabled(uint16_t cw)
{
    zero_commands(&controller);
    /* 从 Quick Stop 恢复时清掉上一次的通信掉线上报 */
    if ((controller.fault == 0u) && (fault_reported != 0u)) {
        canopen_emcy_report(0u, false);
        fault_reported = 0u;
        OD_RAM.x603F_error_code = 0u;
    }
    mode_active = 0;      /* force apply_mode() to re-seed */
    csp_seeded = 0;
    pp_ack = 0;
    pp_prev_bit4 = (cw & CIA402_CW_PP_SETPOINT) ? 1u : 0u;
    vel_in_window_ms = 0u;
    pp_settle_ms = 0u;
    lease_ms = 0u;
    request_fsm_state(&state, MOTOR_MODE);
    cstate = ST_OPERATION_ENABLED;
}

static void state_machine(uint16_t cw, int64_t pos_counts, float vel_out)
{
    const cia402_cmd_t cmd = cia402_decode_cw(cw);
    const uint8_t halt = (cw & CW_HALT) ? 1u : 0u;

    if (cstate == ST_NOT_READY) {
        cstate = ST_SWITCH_ON_DISABLED;
    }

    if (stop_busy) {
        handle_stop_ramp(vel_out);
        return;
    }

    if (cstate == ST_OPERATION_ENABLED) {
        int8_t mode = OD_RAM.x6060_modes_of_operation;

        if ((state.state != MOTOR_MODE) && (state.next_state != MOTOR_MODE)) {
            /* 外部动作用把电机踢出了 MOTOR_MODE（菜单/endpoint）：按故障上报，
             * 必须显式故障复位才能恢复（不能留在 Enabled/Quick Stop，见下）。 */
            OD_RAM.x603F_error_code = 0x1000u;
            canopen_emcy_report(0x1000u, true);
            fault_reported = 1u;
            cstate = ST_FAULT_REACTION;
            reaction_ms = 0u;
            stop_busy = 0;
            return;
        }

        /* 命令租约：只有收到 SYNC/RPDO 才算主站在线。**不能只依赖
         * run_fsm 的 CAN_TIMEOUT**——它只调 zero_commands()、不离开
         * MOTOR_MODE，而本函数每毫秒又把 OD 里的旧目标重新写进控制环，
         * 于是主站掉线后电机仍按最后的目标一直跑（台架实测）。
         * 超时按 CiA 402 的通信故障处理（0x8130 -> Fault Reaction -> Fault）：
         * **不能**只进 Quick Stop Active —— OD 里的控制字还是 0x000F，
         * 下一拍状态机会立刻把驱动重新使能（台架实测），必须靠故障复位
         * 才行，这样主站必须显式确认过才能再动。 */
        if (canopen_take_cmd_lease()) {
            controller.timeout = 0;
            lease_ms = 0u;
        } else if (CAN_TIMEOUT > 0) {
            lease_ms = (uint16_t)(lease_ms + rt_dt_ms);
        }
        if ((CAN_TIMEOUT > 0) && (lease_ms > (uint16_t)CAN_TIMEOUT)) {
            OD_RAM.x603F_error_code = 0x8130u;
            canopen_emcy_report(0x8130u, true);
            fault_reported = 1u;
            cstate = ST_FAULT_REACTION;
            reaction_ms = 0u;
            stop_busy = 0;
            request_fsm_state(&state, MENU_MODE);
            return;
        }

        if (halt) {
            /* Halt option 1: hold with zero velocity, stay enabled. */
            apply_mode(mode, cw, 1u, pos_counts);
            return;
        }
    }

    const cia402_state_t next = cia402_next_state(cstate, cmd);
    if (next == cstate) {
        /* No transition. While enabled the active mode keeps tracking its
         * targets; every other state stays passive. */
        if (cstate == ST_OPERATION_ENABLED) {
            apply_mode(OD_RAM.x6060_modes_of_operation, cw, 0u, pos_counts);
        }
        return;
    }

    switch (cstate) {
    case ST_SWITCHED_ON:
    case ST_QUICK_STOP_ACTIVE:
        if (next != ST_OPERATION_ENABLED) {
            cstate = next;
            break;
        }
        if (!mode_is_supported(OD_RAM.x6060_modes_of_operation) || !PRE_CALIBRATED) {
            /* No angle zero / pole pairs, or a mode we do not implement:
             * refuse to energise instead of driving the gate with garbage. */
            OD_RAM.x603F_error_code = 0x5530u;   /* device hardware */
            canopen_emcy_report(0x5530u, true);
            fault_reported = 1u;
            cstate = ST_FAULT_REACTION;
            reaction_ms = 0u;
            request_fsm_state(&state, MENU_MODE);
            break;
        }
        enter_operation_enabled(cw);
        break;

    case ST_OPERATION_ENABLED: {
        /* Leaving the enabled state: stop option codes decide whether the
         * drive ramps down or drops the gate drive immediately. */
        cia402_state_t target = next;
        float decel = decel_from_od(OD_RAM.x6084_profile_deceleration);
        uint8_t immediate = 0u;

        if (cmd == CIA402_CMD_QUICK_STOP) {
            const int16_t opt = OD_RAM.x605A_quick_stop_option_code;
            if ((opt >= 5) && (opt <= 7)) {
                decel = decel_from_od(OD_RAM.x6085_quick_stop_deceleration);
                target = ST_QUICK_STOP_ACTIVE;
            } else if (opt == 2) {
                decel = decel_from_od(OD_RAM.x6085_quick_stop_deceleration);
                target = ST_SWITCH_ON_DISABLED;
            } else if (opt == 1) {
                target = ST_SWITCH_ON_DISABLED;
            } else {
                /* Option 0 (and reserved values): disable without a ramp. */
                immediate = 1u;
                target = ST_SWITCH_ON_DISABLED;
            }
        } else if (cmd == CIA402_CMD_SWITCH_ON) {
            /* Disable operation (0x07 in the enabled state). */
            immediate = (uint8_t)(OD_RAM.x605C_disable_operation_option_code == 0);
        } else if (cmd == CIA402_CMD_SHUTDOWN) {
            immediate = (uint8_t)(OD_RAM.x605B_shutdown_option_code == 0);
        } else {
            immediate = 1u;    /* disable voltage: no ramp wanted */
        }
        begin_stop(target, decel, immediate);
        break;
    }

    default:
        cstate = next;
        break;
    }
}

/* --------------------------------------------------------------- entry points */

void cia402_init(void)
{
    cstate = ST_NOT_READY;
    cw_prev = 0u;
    reaction_ms = 0u;
    fault_reported = 0u;
    stop_busy = 0u;
    mode_active = 0;
    pp_prev_bit4 = 0u;
    pp_ack = 0u;
    pp_moving = 0u;
    pp_settle_ms = 0u;
    vel_in_window_ms = 0u;
    csp_seeded = 0u;
    vel_in_window_ms = 0u;
    lease_ms = 0u;
    rt_last_cycle = controller.loop_count;
    rt_dt_ms = 0u;
    OD_RAM.x6041_statusword = 0u;
}

void cia402_rt(void)
{
    const float inv_g = inv_gear();
    const int64_t pos_counts = snapshot_pos_counts();
    const float vel_out = comm_encoder.velocity * inv_g;
    const uint16_t cw = OD_RAM.x6040_controlword;

    const uint32_t cycles = (uint32_t)controller.loop_count - rt_last_cycle;
    rt_last_cycle = controller.loop_count;
    rt_dt_ms = cycles / 40u;    /* DT = 25 us */

    update_unit_scale();

    if (controller.fault != 0u) {
        handle_fault(cw, vel_out);
    } else if ((cstate == ST_FAULT) || (cstate == ST_FAULT_REACTION)) {
        handle_cia_fault(cw);
    } else {
        state_machine(cw, pos_counts, vel_out);
    }
    cw_prev = cw;

    publish_values(pos_counts, vel_out);

    uint16_t sw = build_statusword();
    if (cstate == ST_OPERATION_ENABLED) {
        int8_t mode = OD_RAM.x6060_modes_of_operation;
        uint8_t halt = (OD_RAM.x6040_controlword & CW_HALT) ? 1u : 0u;
        sw |= operational_bits(mode, halt, pos_counts, vel_out);
        OD_RAM.x6061_modes_of_operation_display = mode;
    } else {
        /* Masters read 0x6061 back to confirm the mode was accepted. */
        const int8_t sel = OD_RAM.x6060_modes_of_operation;
        OD_RAM.x6061_modes_of_operation_display = mode_is_supported(sel) ? sel : 0;
        vel_in_window_ms = 0u;
    }
    OD_RAM.x6041_statusword = sw;
}

void cia402_slow(void)
{
}

void cia402_nmt_changed(uint8_t nmt_state)
{
    /* NMT Stopped (4) or Reset: the drive must not stay energised.
     * ⚠ 这里由主循环（CANopen 的 NMT 回调）调用，而 cia402_rt() 在 40 kHz ISR 里
     * 跑同一个状态机：先 request_fsm_state() 再改 cstate 中间若被 ISR 抢到
     * （run_fsm 已经把 state 切到 MENU_MODE），state_machine() 会把"外部把我们从
     * MOTOR_MODE 踢出去"当成故障锁存 0x603F，随后这里的 cstate 赋值又让它永远清
     * 不掉。整段必须在临界区里做。 */
    NVIC_DisableIRQ(PWM_ISR);
    if ((nmt_state == 4u) || (nmt_state == 0u)) {
        if (cstate == ST_OPERATION_ENABLED) {
            request_fsm_state(&state, MENU_MODE);
        }
        stop_busy = 0u;
        if ((cstate != ST_FAULT) && (cstate != ST_FAULT_REACTION)) {
            cstate = ST_SWITCH_ON_DISABLED;
        }
        mode_active = 0;
    }
    NVIC_EnableIRQ(PWM_ISR);
}
