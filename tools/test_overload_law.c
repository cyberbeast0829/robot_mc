/*
 * test_overload_law.c
 *
 * 绕组过载热模型（Core/Inc/overload_law.h）的 host 回归测试。
 *
 * 覆盖：关闭/未配置、IEC 60255-149 反时限解析解、连续额定不跳、指数冷却、
 *       热态起步、预警回差、fold-back 曲线、NaN 冻结、dt 钳位、q 上限。
 *
 * 运行：make hosttest
 */

#include <stdio.h>
#include <stdint.h>
#include <math.h>

#include "overload_law.h"

static int failures;

#define CHECK(cond) do{ \
    if(!(cond)){ \
        printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
        failures++; \
    } \
}while(0)

#define CHECK_NEAR(a, b, tol) CHECK(fabsf((float)(a) - (float)(b)) <= (tol))

static ml_overload_args make_args(void)
{
    ml_overload_args a;
    a.i = 0.0f;
    a.i_cont = 4.0f;
    a.tau = 30.0f;
    a.cool_tau = 0.0f;
    a.warn = 0.8f;
    a.foldback = 0.0f;
    a.i_max = 12.0f;
    a.enabled = 1;
    return a;
}

/* 冷态解析跳闸时间：t = τ·ln(S/(S−1)), S=(I/Ic)² */
static float t_cold(float ic, float i, float tau)
{
    float s = (i/ic)*(i/ic);
    return tau*logf(s/(s - 1.0f));
}

/* 跑 seconds 秒；返回 1 = 跳闸。dt 固定 1 ms。 */
static int run(const ml_overload_args *a, ml_overload_t *s, float seconds)
{
    long n = (long)(seconds/0.001f + 0.5f);
    long k;
    for (k = 0; k < n; k++) {
        if (ml_overload_step(a, s, 0.001f) & ML_OL_TRIP) { return 1; }
    }
    return 0;
}

/* 跑到跳闸，返回耗时（s）；未跳返回 -1 */
static float time_to_trip(const ml_overload_args *a, ml_overload_t *s, float limit)
{
    long n = (long)(limit/0.001f + 0.5f);
    long k;
    for (k = 1; k <= n; k++) {
        if (ml_overload_step(a, s, 0.001f) & ML_OL_TRIP) { return 0.001f*(float)k; }
    }
    return -1.0f;
}

static void test_disabled(void)
{
    ml_overload_args a = make_args();
    ml_overload_t s = {0.0f, 0};
    a.enabled = 0;
    a.i = 10.0f;
    CHECK(run(&a, &s, 10.0f) == 0);
    CHECK((s.flags & ML_OL_TRIP) == 0);
    CHECK(ml_overload_cap(&a, &s) == a.i_max);
    /* 总开关关闭时仍积分：重新打开要有真实的热状态 */
    CHECK(ml_overload_h(&s, a.i_cont) > 0.0f);
}

static void test_unconfigured(void)
{
    ml_overload_args a = make_args();
    ml_overload_t s = {0.0f, 0};
    a.i = 10.0f;

    a.i_cont = 0.0f;
    CHECK(run(&a, &s, 10.0f) == 0);
    CHECK(s.q == 0.0f);

    a = make_args();
    a.tau = 0.0f;
    CHECK(run(&a, &s, 10.0f) == 0);
    CHECK(s.q == 0.0f);
}

static void test_analytic_trip_times(void)
{
    static const float mult[] = {1.1f, 1.5f, 2.0f, 3.0f, 4.0f};
    unsigned k;

    for (k = 0; k < sizeof(mult)/sizeof(mult[0]); k++) {
        ml_overload_args a = make_args();
        ml_overload_t s = {0.0f, 0};
        float expect = t_cold(a.i_cont, mult[k]*a.i_cont, a.tau);
        float got;

        a.i = mult[k]*a.i_cont;
        got = time_to_trip(&a, &s, 2.0f*expect + 1.0f);
        CHECK(got > 0.0f);
        if (got > 0.0f) {
            /* Euler 1 ms 对 τ=30 s：误差应远小于 1% */
            CHECK_NEAR(got, expect, 0.01f*expect + 0.02f);
        }
    }
}

static void test_continuous_is_sustainable(void)
{
    ml_overload_args a = make_args();
    ml_overload_t s = {0.0f, 0};
    a.i = a.i_cont;
    CHECK(run(&a, &s, 150.0f) == 0);      /* 5τ，理论上永远不跳 */
    CHECK(ml_overload_h(&s, a.i_cont) > 0.99f);
    CHECK((s.flags & ML_OL_WARN) != 0);
}

static void test_cooling(void)
{
    ml_overload_args a = make_args();
    ml_overload_t s = {0.0f, 0};
    float q0 = 0.5f*a.i_cont*a.i_cont;

    s.q = q0;
    a.i = 0.0f;
    CHECK(run(&a, &s, a.tau) == 0);
    CHECK_NEAR(s.q, q0/expf(1.0f), 0.01f*q0);
}

static void test_hot_start(void)
{
    ml_overload_args a = make_args();
    ml_overload_t s = {0.0f, 0};
    float cold, hot, sb, expect;

    /* 冷态 2× */
    a.i = 2.0f*a.i_cont;
    cold = time_to_trip(&a, &s, 60.0f);

    /* 先在 1.2× 跑 10 s，再 2× */
    a = make_args();
    s.q = 0.0f;
    s.flags = 0;
    a.i = 1.2f*a.i_cont;
    CHECK(run(&a, &s, 10.0f) == 0);
    sb = s.q/(a.i_cont*a.i_cont);
    CHECK(sb > 0.2f);

    a.i = 2.0f*a.i_cont;
    hot = time_to_trip(&a, &s, 60.0f);
    expect = a.tau*logf((4.0f - sb)/3.0f);   /* S=4 */
    CHECK(hot > 0.0f);
    CHECK_NEAR(hot, expect, 0.02f*expect + 0.02f);
    CHECK(hot < cold);
}

static void test_warn_hysteresis(void)
{
    ml_overload_args a = make_args();
    ml_overload_t s = {0.0f, 0};
    float ic2 = a.i_cont*a.i_cont;

    a.i = 0.0f;

    s.q = 0.79f*ic2;
    ml_overload_step(&a, &s, 0.001f);
    CHECK((s.flags & ML_OL_WARN) == 0);

    s.q = 0.81f*ic2;
    ml_overload_step(&a, &s, 0.001f);
    CHECK((s.flags & ML_OL_WARN) != 0);

    s.q = 0.77f*ic2;                         /* 回差内：保持 */
    ml_overload_step(&a, &s, 0.001f);
    CHECK((s.flags & ML_OL_WARN) != 0);

    s.q = 0.74f*ic2;                         /* 低于 0.8−0.05：清除 */
    ml_overload_step(&a, &s, 0.001f);
    CHECK((s.flags & ML_OL_WARN) == 0);
}

static void test_foldback(void)
{
    ml_overload_args a = make_args();
    ml_overload_t s = {0.0f, 0};
    float ic2 = a.i_cont*a.i_cont;

    a.foldback = 0.9f;                       /* h=1 → 0.9·4 = 3.6 A */
    s.q = 0.64f*ic2;                         /* h=0.64 < warn */
    CHECK(ml_overload_cap(&a, &s) == a.i_max);

    s.q = 0.8f*ic2;                          /* h=warn：仍不降 */
    CHECK_NEAR(ml_overload_cap(&a, &s), a.i_max, 1e-5f);

    s.q = 0.9f*ic2;
    CHECK_NEAR(ml_overload_cap(&a, &s), 7.8f, 1e-4f);   /* 12 + (3.6−12)·0.5 */

    s.q = ic2;                               /* h=1：端点是 0.9·Ic */
    CHECK_NEAR(ml_overload_cap(&a, &s), 3.6f, 1e-4f);

    a.foldback = 0.0f;
    CHECK(ml_overload_cap(&a, &s) == a.i_max);
}

static void test_nan_freezes(void)
{
    ml_overload_args a = make_args();
    ml_overload_t s = {0.0f, 0};
    float q0;

    s.q = 0.3f*a.i_cont*a.i_cont;
    q0 = s.q;
    a.i = NAN;
    CHECK(ml_overload_step(&a, &s, 0.001f) & ML_OL_INVALID);
    CHECK(s.q == q0);

    a.i = 2.0f*a.i_cont;
    CHECK((ml_overload_step(&a, &s, 0.001f) & ML_OL_INVALID) == 0);
    CHECK(s.q > q0);
}

static void test_dt_clamp(void)
{
    ml_overload_args a = make_args();
    ml_overload_t s = {0.0f, 0};
    int k, tripped = 0;

    a.i = 2.0f*a.i_cont;
    /* dt=0.5 被钳到 0.1 s；8.6 s 需要 ~87 拍，而不是 18 拍 */
    for (k = 0; k < 20; k++) {
        if (ml_overload_step(&a, &s, 0.5f) & ML_OL_TRIP) { tripped = 1; }
    }
    CHECK(tripped == 0);
    for (k = 0; k < 100; k++) {
        if (ml_overload_step(&a, &s, 0.5f) & ML_OL_TRIP) { tripped = 1; }
    }
    CHECK(tripped != 0);
}

static void test_q_cap(void)
{
    ml_overload_args a = make_args();
    ml_overload_t s = {0.0f, 0};

    a.i = 1000.0f;
    CHECK(ml_overload_step(&a, &s, 0.1f) & ML_OL_TRIP);
    CHECK(isfinite(s.q));
    CHECK(s.q <= 16.0f*a.i_cont*a.i_cont + 1e-2f);
}

int main(void)
{
    test_disabled();
    test_unconfigured();
    test_analytic_trip_times();
    test_continuous_is_sustainable();
    test_cooling();
    test_hot_start();
    test_warn_hysteresis();
    test_foldback();
    test_nan_freezes();
    test_dt_clamp();
    test_q_cap();

    if (failures == 0) {
        printf("test_overload_law: all tests passed\n");
        return 0;
    }
    printf("test_overload_law: %d failure(s)\n", failures);
    return 1;
}
