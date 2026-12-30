/*
 * position_law.h
 *
 * Exact multi-turn position helpers shared by the firmware and the host tests.
 *
 * The absolute position is kept as an int64 motor-count value for the whole
 * time the drive is powered.  float32 is only ever used for a *difference*
 * that has first been formed in the integer domain (local position / following
 * error).  Converting the absolute count to float and subtracting afterwards
 * loses the low bits once the rotor has passed 2^24 counts (256 motor turns),
 * which is the bug this module exists to prevent.
 *
 * This header deliberately depends on nothing but <stdint.h> and <limits.h>
 * so tools/test_position_law.c can include it directly.
 */

#ifndef INC_POSITION_LAW_H_
#define INC_POSITION_LAW_H_

#include <stdint.h>
#include <limits.h>

/* Double-precision pi for conversions that run at the outer-loop / protocol
 * rate.  float TWO_PI_F is intentionally not used here: the product of a large
 * count and float pi would quantise the result before the cast. */
#define POS_D_TWO_PI 6.283185307179586476925286766559

/* Exact absolute multi-turn count: (int64)turns*CPR + wrapped.
 * int32 turns * 65536 needs 47 bits at the ends of its range, so the old int32
 * count_multi wrapped at +/-32768 turns. */
static inline int64_t pl_count_abs(int32_t turns, int32_t wrapped, int32_t cpr)
{
	return (int64_t)turns * (int64_t)cpr + (int64_t)wrapped;
}

static inline double pl_delta_counts_to_rad_d(int64_t delta, int32_t cpr)
{
	if (cpr <= 0) { return 0.0; }
	return (double)delta * POS_D_TWO_PI / (double)cpr;
}

/* Difference (in motor counts) -> output-shaft rad, as float.  The subtraction
 * must have happened in the integer domain before this is called. */
static inline float pl_delta_counts_to_out_rad(int64_t delta, int32_t cpr, float inv_gr)
{
	return (float)(pl_delta_counts_to_rad_d(delta, cpr) * (double)inv_gr);
}

static inline double pl_counts_to_out_rad_d(int64_t counts, int32_t cpr, double inv_gr)
{
	return pl_delta_counts_to_rad_d(counts, cpr) * inv_gr;
}

/* Same soft-limit rule as ml_pos_cmd_range()/ml_pos_cmd_clamp() in
 * motion_law.h, but on exact counts.  With limits enabled:
 *   inside  -> [p_min, p_max]
 *   outside -> allow the side towards the current measured position, never
 *              farther out than p_meas.
 * Disabled -> lo = INT64_MIN, hi = INT64_MAX. */
static inline void pl_pos_range_counts(int64_t p_meas, int64_t p_min, int64_t p_max,
                                       int enabled, int64_t *lo, int64_t *hi)
{
	*lo = INT64_MIN;
	*hi = INT64_MAX;
	if (!enabled) { return; }
	*lo = p_min;
	*hi = p_max;
	if (p_meas > p_max) { *hi = p_meas; }
	else if (p_meas < p_min) { *lo = p_meas; }
}

static inline int64_t pl_pos_clamp_counts(int64_t p, int64_t p_meas,
                                          int64_t p_min, int64_t p_max, int enabled)
{
	int64_t lo, hi;
	pl_pos_range_counts(p_meas, p_min, p_max, enabled, &lo, &hi);
	if (p < lo) { return lo; }
	if (p > hi) { return hi; }
	return p;
}

static inline int64_t pl_round_i64(double x)
{
	return (x >= 0.0) ? (int64_t)(x + 0.5) : (int64_t)(x - 0.5);
}

/* CiA 402 user units are output-shaft units per output revolution.  GR is a
 * runtime float; using double here keeps the integer target exact to the user
 * unit even when |user| > 2^24.  cpr is the encoder's motor-side CPR. */
static inline int64_t pl_user_to_counts(int64_t user, double gr, double units, int32_t cpr)
{
	if (!(gr > 0.0)) { gr = 1.0; }
	if (!(units > 0.0)) { units = 65536.0; }
	return pl_round_i64((double)user * gr * (double)cpr / units);
}

static inline int64_t pl_counts_to_user_round(int64_t counts, double gr, double units,
                                              int32_t cpr)
{
	if (!(gr > 0.0)) { gr = 1.0; }
	if (!(units > 0.0)) { units = 65536.0; }
	return pl_round_i64((double)counts * units / (gr * (double)cpr));
}

#endif /* INC_POSITION_LAW_H_ */
