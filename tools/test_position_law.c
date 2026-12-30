/*
 * test_position_law.c
 *
 * Host regression for the exact multi-turn position helpers and local-frame
 * planner translation:
 *   - absolute count stays exact past +/-32768 motor turns (old int32 wrapped)
 *   - a one-count local difference remains representable at 15000 turns
 *     (old float angle_multiturn has ~81-count steps there)
 *   - user-unit <-> motor-count conversion round-trips at high turn counts
 *   - count-domain soft-limit clamping follows ml_pos_cmd_clamp semantics
 *   - translating planner state keeps its output/velocity continuous
 *
 * Run: make hosttest
 */

#include <stdio.h>
#include <stdint.h>
#include <math.h>
#include <string.h>

#include "position_law.h"
#include "motion_law.h"

static int failures;

#define CHECK(cond) do{ \
	if(!(cond)){ \
		printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
		failures++; \
	} \
}while(0)

#define CHECK_NEAR(a, b, tol) CHECK(fabsf((float)(a) - (float)(b)) <= (tol))

static const int32_t CPR = 65536;

static void test_count_abs(void)
{
	/* The old int32 turns*CPR wrapped at these values. */
	CHECK(pl_count_abs(32768, 0, CPR) == 2147483648LL);
	CHECK(pl_count_abs(32769, 0, CPR) == 2147549184LL);
	CHECK(pl_count_abs(-32769, CPR - 1, CPR)
	      == (int64_t)(-32769) * CPR + (CPR - 1));
	CHECK(pl_count_abs(INT32_MAX, CPR - 1, CPR)
	      == (int64_t)INT32_MAX * CPR + (CPR - 1));
	CHECK(pl_count_abs(INT32_MIN, 0, CPR)
	      == (int64_t)INT32_MIN * CPR);
}

static void test_local_precision(void)
{
	const int32_t turns = 15000;
	const int64_t origin = pl_count_abs(turns, 12345, CPR);
	const float inv_gr = 1.0f / 9.0f;

	/* One motor count away from the origin must still be a non-zero local
	 * angle.  At 15000 turns the old absolute float angle had a step of
	 * 0.0078125 rad (~81 counts), so this difference used to round to zero. */
	float one_count = pl_delta_counts_to_out_rad(1, CPR, inv_gr);
	float expect = (float)(POS_D_TWO_PI / (double)CPR / 9.0);
	CHECK(one_count != 0.0f);
	CHECK_NEAR(one_count, expect, 1e-12f);

	/* Compare against the legacy absolute-float calculation to keep the
	 * regression visible if someone reintroduces it. */
	float old0 = (float)(6.2831853f * (float)origin / (float)CPR);
	float old1 = (float)(6.2831853f * (float)(origin + 1) / (float)CPR);
	CHECK(old1 == old0);

	/* A local difference of +/-POS_FRAME_MAX_TURNS * CPR (32 turns) is still
	 * far below 2^24, so motion.c's float path is exact to sub-count. */
	float local32 = pl_delta_counts_to_out_rad((int64_t)32 * CPR, CPR, inv_gr);
	CHECK(local32 > 22.0f && local32 < 22.4f);
}

static void test_user_units(void)
{
	const double gr = 9.0;
	const double units = 65536.0;
	const int64_t counts = pl_count_abs(15000, 0, CPR);   /* 983040000 */
	const int64_t user = pl_counts_to_user_round(counts, gr, units, CPR);

	/* GR=9 with 65536 user units/output rev -> exactly 9 motor counts per
	 * user unit, so the round-trip error must be at most half that. */
	const int64_t back = pl_user_to_counts(user, gr, units, CPR);
	int64_t err = back - counts;
	if (err < 0) { err = -err; }
	CHECK(err <= 5);

	/* A one-user-unit target change at high absolute position must survive. */
	const int64_t user_plus = pl_counts_to_user_round(counts + 9, gr, units, CPR);
	CHECK(user_plus == user + 1);
	int64_t back2 = pl_user_to_counts(user_plus, gr, units, CPR) - (counts + 9);
	if (back2 < 0) { back2 = -back2; }
	CHECK(back2 <= 5);
}

static void test_count_limits(void)
{
	int64_t lo, hi;

	pl_pos_range_counts(110, 0, 100, 1, &lo, &hi);
	CHECK(lo == 0 && hi == 110);
	CHECK(pl_pos_clamp_counts(120, 110, 0, 100, 1) == 110);
	CHECK(pl_pos_clamp_counts(80, 110, 0, 100, 1) == 80);

	pl_pos_range_counts(-110, -100, 0, 1, &lo, &hi);
	CHECK(lo == -110 && hi == 0);
	CHECK(pl_pos_clamp_counts(-120, -110, -100, 0, 1) == -110);

	pl_pos_range_counts(5, 0, 100, 1, &lo, &hi);
	CHECK(lo == 0 && hi == 100);
	CHECK(pl_pos_clamp_counts(200, 5, 0, 100, 1) == 100);

	pl_pos_range_counts(5, 0, 100, 0, &lo, &hi);
	CHECK(lo == INT64_MIN && hi == INT64_MAX);
	CHECK(pl_pos_clamp_counts(123456, 5, 0, 100, 0) == 123456);
}

static void test_planner_translate(void)
{
	ml_trap_t tr;
	memset(&tr, 0, sizeof(tr));
	CHECK(ml_trap_plan(&tr, 10.0f, 0.0f, 0.0f, 5.0f, 10.0f, 10.0f) == 1);
	tr.t = 0.2f;

	float p0, v0, p1, v1;
	ml_trap_eval(&tr, tr.t, &p0, &v0, NULL);
	const float d = -37.5f;
	ml_trap_translate(&tr, d);
	ml_trap_eval(&tr, tr.t, &p1, &v1, NULL);
	CHECK_NEAR(p1 - p0, d, 2e-5f);
	CHECK_NEAR(v1, v0, 0.0f);

	/* Translating the state and goal together must not make the planner see a
	 * spurious new goal when it is stepped with the translated goal. */
	const float goal = tr.goal;
	int moved_before = ml_trap_step(&tr, 0.001f, goal, 5.0f, 10.0f, 10.0f, &p1, &v1);
	CHECK(moved_before == 1);

	ml_posf_t pf;
	memset(&pf, 0, sizeof(pf));
	ml_posf_reset(&pf, 1.25f, 0.0f);
	ml_posf_translate(&pf, -5.0f);
	CHECK_NEAR(pf.pos, -3.75f, 1e-6f);

	ml_scurve_t sc;
	memset(&sc, 0, sizeof(sc));
	ml_scurve_reset(&sc, 2.0f, 0.0f);
	sc.goal = 20.0f;
	sc.seg_x0 = 2.0f;
	ml_scurve_translate(&sc, -100.0f);
	CHECK_NEAR(sc.x, -98.0f, 1e-6f);
	CHECK_NEAR(sc.goal, -80.0f, 1e-6f);
	CHECK_NEAR(sc.seg_x0, -98.0f, 1e-6f);
}

int main(void)
{
	test_count_abs();
	test_local_precision();
	test_user_units();
	test_count_limits();
	test_planner_translate();

	if (failures != 0) {
		printf("test_position_law: %d failure(s)\n", failures);
		return 1;
	}
	printf("test_position_law: all tests passed\n");
	return 0;
}
