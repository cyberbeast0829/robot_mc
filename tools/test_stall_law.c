/*
 * test_stall_law.c
 *
 * 堵转 / 卡死判据（Core/Inc/stall_law.h）的 host 侧回归测试。
 *
 * 覆盖：关闭开关、无运动指令、电流不足、正常跟随、真实卡死、去抖复位、
 *       慢加速不误报、指令超过电机能力（预期会报）、NaN、dt 限幅、绝对误差下限。
 *
 * 运行：make hosttest
 */

#include <stdio.h>
#include <stdint.h>
#include <math.h>

#include "stall_law.h"

static int failures;

#define CHECK(cond) do{ \
    if(!(cond)){ \
        printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
        failures++; \
    } \
}while(0)

#define CHECK_NEAR(a, b, tol) CHECK(fabsf((float)(a) - (float)(b)) <= (tol))

#define ALL_GATES (ML_STALL_CMD | ML_STALL_ERR | ML_STALL_CUR)

static ml_stall_args make_args(void)
{
    ml_stall_args a;
    a.v_ref = 1.0f;
    a.v_fb = 1.0f;
    a.i_meas = 0.0f;
    a.i_lim = 4.0f;
    a.v_min = 0.3f;
    a.err_frac = 0.5f;
    a.err_min = 0.15f;
    a.i_frac = 0.85f;
    a.debounce = 0.25f;
    a.enabled = 1;
    return a;
}

/* 以 dt 步长跑 n 步，返回第一次跳闸的步号（1 起），没跳返回 0 */
static int run_until_trip(const ml_stall_args *a, ml_stall_t *s, float dt, int n)
{
    int k;
    for (k = 1; k <= n; k++) {
        if (ml_stall_step(a, s, dt)) { return k; }
    }
    return 0;
}

static void test_disabled(void)
{
    ml_stall_args a = make_args();
    ml_stall_t s = {0, 0};
    a.enabled = 0;
    a.v_fb = 0.0f;
    a.i_meas = 4.0f;
    CHECK(run_until_trip(&a, &s, 0.001f, 2000) == 0);
    CHECK(s.t == 0.0f);
}

static void test_no_motion_command(void)
{
    ml_stall_args a = make_args();
    ml_stall_t s = {0, 0};
    a.v_ref = 0.2f;      /* < v_min */
    a.v_fb = 0.0f;
    a.i_meas = 4.0f;
    CHECK(run_until_trip(&a, &s, 0.001f, 2000) == 0);
    CHECK((s.flags & ML_STALL_CMD) == 0);
    CHECK((s.flags & ML_STALL_ERR) != 0);
    CHECK((s.flags & ML_STALL_CUR) != 0);
}

static void test_current_below_limit(void)
{
    ml_stall_args a = make_args();
    ml_stall_t s = {0, 0};
    a.v_fb = 0.0f;
    a.i_meas = 3.3f;     /* < 0.85 * 4 = 3.4 */
    CHECK(run_until_trip(&a, &s, 0.001f, 2000) == 0);
    CHECK((s.flags & ML_STALL_CUR) == 0);
    a.i_meas = 3.5f;
    CHECK(run_until_trip(&a, &s, 0.001f, 100) == 0);   /* 计时刚起步，未到 debounce */
    CHECK((s.flags & ML_STALL_CUR) != 0);
}

static void test_normal_tracking(void)
{
    ml_stall_args a = make_args();
    ml_stall_t s = {0, 0};
    a.v_fb = 0.9f;       /* 误差 0.1 < max(0.5, 0.15) */
    a.i_meas = 4.0f;
    CHECK(run_until_trip(&a, &s, 0.001f, 2000) == 0);
    CHECK((s.flags & ML_STALL_ERR) == 0);
}

static void test_jam_trips_after_debounce(void)
{
    ml_stall_args a = make_args();
    ml_stall_t s = {0, 0};
    int k;
    a.v_fb = 0.0f;
    a.i_meas = 4.0f;
    /* float 累加 0.001 有舍入误差，只要求落在 0.25 s 附近（±10 拍） */
    k = run_until_trip(&a, &s, 0.001f, 2000);
    CHECK(k >= 240 && k <= 260);
    CHECK((s.flags & ALL_GATES) == ALL_GATES);
    /* 之后继续调用仍然报（锁存由调用方负责，这里只保证不会撤销） */
    CHECK(ml_stall_step(&a, &s, 0.001f) == 1);
}

static void test_debounce_resets(void)
{
    ml_stall_args a = make_args();
    ml_stall_t s = {0, 0};
    int k;
    a.v_fb = 0.0f;
    a.i_meas = 4.0f;
    for (k = 0; k < 200; k++) {
        CHECK(ml_stall_step(&a, &s, 0.001f) == 0);
    }
    CHECK(s.t > 0.19f);
    a.v_fb = 1.0f;                      /* 一拍正常就清零 */
    CHECK(ml_stall_step(&a, &s, 0.001f) == 0);
    CHECK(s.t == 0.0f);
    a.v_fb = 0.0f;
    for (k = 0; k < 200; k++) {
        CHECK(ml_stall_step(&a, &s, 0.001f) == 0);
    }
    CHECK(s.t > 0.19f);
}

static void test_slow_accel_no_trip(void)
{
    ml_stall_args a = make_args();
    ml_stall_t s = {0, 0};
    int k;
    /* 参考匀速爬升到 5 rad/s；反馈跟踪但有固定小滞后 0.1 rad/s（< err_min） */
    for (k = 0; k < 5000; k++) {
        a.v_ref = 0.2f + 0.001f*(float)k;
        a.v_fb = a.v_ref - 0.1f;
        a.i_meas = 4.0f;
        CHECK(ml_stall_step(&a, &s, 0.001f) == 0);
    }
    /* 相对滞后 30%（< frac 0.5）也不报 */
    for (k = 0; k < 5000; k++) {
        a.v_ref = 0.2f + 0.001f*(float)k;
        a.v_fb = 0.7f*a.v_ref;
        a.i_meas = 4.0f;
        CHECK(ml_stall_step(&a, &s, 0.001f) == 0);
    }
}

static void test_command_exceeds_plant(void)
{
    ml_stall_args a = make_args();
    ml_stall_t s = {0, 0};
    int k;
    /* 指令 2 rad/s、实际只有 0.2 rad/s（10%）：误差 > 0.5*|v_ref| 且电流饱和。
     * 这在物理上就是"推不动"，按设计会报 —— 文档里提示要先核对 accel_limit
     * 与 a_max = KT*GR*I_MAX/J，避免把"加速度设得比电机能力还大"当成堵转。 */
    a.v_ref = 2.0f;
    a.v_fb = 0.2f;
    a.i_meas = 4.0f;
    k = run_until_trip(&a, &s, 0.001f, 2000);
    CHECK(k >= 240 && k <= 260);
}

static void test_abs_error_floor(void)
{
    ml_stall_args a = make_args();
    ml_stall_t s = {0, 0};
    a.v_ref = 0.31f;
    a.v_fb = 0.20f;      /* 误差 0.11 < max(0.155, 0.15) */
    a.i_meas = 4.0f;
    CHECK(run_until_trip(&a, &s, 0.001f, 2000) == 0);
    a.v_fb = 0.10f;      /* 误差 0.21 > 0.155 */
    CHECK(run_until_trip(&a, &s, 0.001f, 400) > 200);
}

static void test_nan_and_dt(void)
{
    ml_stall_args a = make_args();
    ml_stall_t s = {0, 0};
    a.v_ref = 1.0f;
    a.v_fb = 0.0f;
    a.i_meas = 4.0f;
    CHECK(ml_stall_step(&a, &s, NAN) == 0);
    CHECK(s.t == 0.0f);
    a.v_fb = NAN;
    CHECK(ml_stall_step(&a, &s, 0.001f) == 0);
    CHECK(s.t == 0.0f);
    a.v_fb = 0.0f;
    a.i_meas = NAN;
    CHECK(ml_stall_step(&a, &s, 0.001f) == 0);
    CHECK(s.t == 0.0f);

    /* 主循环被拖慢：单次 dt 被钳到 0.1 s，不会一步跳过 0.25 s 的去抖 */
    a.i_meas = 4.0f;
    CHECK(ml_stall_step(&a, &s, 0.5f) == 0);
    CHECK_NEAR(s.t, 0.1f, 1e-6f);
    CHECK(ml_stall_step(&a, &s, 0.5f) == 0);
    CHECK(ml_stall_step(&a, &s, 0.5f) == 1);
}

static void test_zero_i_lim(void)
{
    ml_stall_args a = make_args();
    ml_stall_t s = {0, 0};
    a.v_fb = 0.0f;
    a.i_lim = 0.0f;      /* 未配置电流上限：不做电流判定，不能误报 */
    a.i_meas = 10.0f;
    CHECK(run_until_trip(&a, &s, 0.001f, 2000) == 0);
    CHECK((s.flags & ML_STALL_CUR) == 0);
}

int main(void)
{
    test_disabled();
    test_no_motion_command();
    test_current_below_limit();
    test_normal_tracking();
    test_jam_trips_after_debounce();
    test_debounce_resets();
    test_slow_accel_no_trip();
    test_command_exceeds_plant();
    test_abs_error_floor();
    test_nan_and_dt();
    test_zero_i_lim();

    if (failures == 0) {
        printf("test_stall_law: all tests passed\n");
        return 0;
    }
    printf("test_stall_law: %d failure(s)\n", failures);
    return 1;
}
