/*
 * test_motion_law.c
 *
 * 速度环 / 位置环纯数学部分的 host 侧回归测试（不需要目标板）。
 *
 * 覆盖：
 *   - 钳位与速度设定值斜率限制（NaN 目标不能把设定值锁死）
 *   - 速度 PI：零误差、纯 P、限幅、抗饱和（饱和期间积分不累积）、NaN 输入
 *   - 位置 P
 *   - 位置跟随误差故障：阈值、去抖时间、饱和时不判定、0 = 关闭
 *   - PLL 增益的离散稳定性钳位
 *   - PLL 收敛（匀速、静止零速吸附、单圈回绕）
 *
 * 运行：make hosttest
 */

#include <stdio.h>
#include <stdint.h>
#include <string.h>
#include <math.h>

#include "motion_law.h"

static int failures;

#define CHECK(cond) do{ \
    if(!(cond)){ \
        printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
        failures++; \
    } \
}while(0)

#define CHECK_NEAR(a, b, tol) CHECK(fabsf((float)(a) - (float)(b)) <= (tol))

#define DT25 0.000025f

static void test_clamp(void)
{
    CHECK_NEAR(ml_clampf(1.0f, -2.0f, 2.0f), 1.0f, 0.0f);
    CHECK_NEAR(ml_clampf(-3.0f, -2.0f, 2.0f), -2.0f, 0.0f);
    CHECK_NEAR(ml_clampf(3.0f, -2.0f, 2.0f), 2.0f, 0.0f);
}

static void test_slew(void)
{
    /* accel 关闭：直接跟随 */
    CHECK_NEAR(ml_slew(0.0f, 5.0f, 0.0f, DT25), 5.0f, 0.0f);

    /* accel = 1000 rad/s^2，一拍 25 us 只能走 0.025 rad/s */
    float v = 0.0f;
    int steps = 0;
    while (v < 1.0f && steps < 1000) { v = ml_slew(v, 1.0f, 1000.0f, DT25); steps++; }
    CHECK_NEAR(v, 1.0f, 1e-5f);
    CHECK(steps >= 40 && steps <= 41);  /* 1.0 / 0.025 = 40 拍（float32 累积误差 ±1 拍） */

    /* 反方向同样受限 */
    CHECK_NEAR(ml_slew(0.0f, -1.0f, 1000.0f, DT25), -0.025f, 1e-6f);

    /* NaN 目标：保持当前值，不把 NaN 传下去 */
    CHECK_NEAR(ml_slew(0.5f, NAN, 1000.0f, DT25), 0.5f, 0.0f);
    CHECK_NEAR(ml_slew(0.5f, NAN, 0.0f, DT25), 0.5f, 0.0f);
}

static void test_vel_pi(void)
{
    float integ = 0.0f;

    /* 零误差、无积分 → 0 */
    CHECK_NEAR(ml_vel_pi(5.0f, 25.0f, 4.0f, &integ, 0.0f, 0.0f, 0.0002f), 0.0f, 0.0f);

    /* 纯 P：err = 0.1 rad/s，gain = 5 A/(rad/s) → 0.5 A */
    integ = 0.0f;
    CHECK_NEAR(ml_vel_pi(5.0f, 0.0f, 4.0f, &integ, 0.1f, 0.0f, 0.0002f), 0.5f, 1e-6f);

    /* 限幅：err 很大 → 输出正好等于 i_max */
    integ = 0.0f;
    CHECK_NEAR(ml_vel_pi(5.0f, 25.0f, 1.0f, &integ, 100.0f, 0.0f, 0.0002f), 1.0f, 0.0f);
    CHECK(fabsf(integ) <= 1.0f + 1e-6f);

    /* 抗饱和：持续饱和 5000 拍后，积分器不得远离 ±i_max，
     * 且误差反向时输出要能很快离开饱和（不会因为积分顶住而迟钝） */
    integ = 0.0f;
    for (int i = 0; i < 5000; i++) {
        (void)ml_vel_pi(5.0f, 25.0f, 1.0f, &integ, 100.0f, 0.0f, 0.0002f);
    }
    CHECK(fabsf(integ) <= 1.0f + 1e-6f);

    float iq = 1.0f;
    int steps = 0;
    while (iq >= 1.0f && steps < 1000) {
        iq = ml_vel_pi(5.0f, 25.0f, 1.0f, &integ, -5.0f, 0.0f, 0.0002f);
        steps++;
    }
    CHECK(steps < 20);                  /* 0.99^n 衰减：约 3 拍就足够了 */

    /* NaN 输入 → 0 输出并清积分（绝不让 NaN 进电流环） */
    integ = 0.7f;
    CHECK_NEAR(ml_vel_pi(5.0f, 25.0f, 4.0f, &integ, NAN, 0.0f, 0.0002f), 0.0f, 0.0f);
    CHECK_NEAR(integ, 0.0f, 0.0f);
    integ = 0.7f;
    CHECK_NEAR(ml_vel_pi(5.0f, 25.0f, 4.0f, &integ, 0.0f, NAN, 0.0002f), 0.0f, 0.0f);
    CHECK_NEAR(integ, 0.0f, 0.0f);

    /* 电流限幅为 0（客户端显式要求零电流）→ 输出 0、积分清掉 */
    integ = 0.7f;
    CHECK_NEAR(ml_vel_pi(5.0f, 25.0f, 0.0f, &integ, 1.0f, 0.0f, 0.0002f), 0.0f, 0.0f);
    CHECK_NEAR(integ, 0.0f, 0.0f);

    /* 长稳态后积分应当逼近负载转矩对应的电流 */
    integ = 0.0f;
    for (int i = 0; i < 2000; i++) {
        (void)ml_vel_pi(5.0f, 25.0f, 4.0f, &integ, 0.0f, -0.01f, 0.0002f);
    }
    CHECK(integ > 0.0f);
    CHECK(integ < 4.0f);
}

static void test_pos_p(void)
{
    CHECK_NEAR(ml_pos_p(15.0f, 1.0f, 0.1f, 0.0f), 1.5f, 1e-6f);       /* 0.1 rad → 1.5 rad/s */
    CHECK_NEAR(ml_pos_p(15.0f, 1.0f, 0.0f, 2.0f), 2.0f, 1e-6f);        /* 纯前馈 */
    CHECK_NEAR(ml_pos_p(15.0f, 0.0f, 0.1f, 2.0f), 1.5f, 1e-6f);        /* 前馈关闭 */
    CHECK_NEAR(ml_pos_p(15.0f, 1.0f, NAN, 0.0f), 0.0f, 0.0f);          /* NaN 误差 → 0 */
    CHECK_NEAR(ml_pos_p(15.0f, 1.0f, 0.0f, NAN), 0.0f, 0.0f);          /* NaN 前馈 → 0 */
}

static void test_pos_fault(void)
{
    float timer = 0.0f;

    /* 阈值 0.5 rad，位置环周期 250 us：0.1 s 需要 400 拍（float32 累积，留一拍的余量） */
    int latched = 0;
    for (int i = 0; i < 399; i++) { latched |= ml_pos_fault(0.5f, &timer, 1.0f, 0, 0.00025f); }
    CHECK(latched == 0);
    for (int i = 0; i < 5; i++) { latched |= ml_pos_fault(0.5f, &timer, 1.0f, 0, 0.00025f); }
    CHECK(latched == 1);

    /* 误差回到阈值内 → 计时清零 */
    timer = 0.0f;
    for (int i = 0; i < 300; i++) { (void)ml_pos_fault(0.5f, &timer, 1.0f, 0, 0.00025f); }
    CHECK(timer > 0.05f);
    (void)ml_pos_fault(0.5f, &timer, 0.1f, 0, 0.00025f);
    CHECK_NEAR(timer, 0.0f, 0.0f);

    /* 速度限幅饱和（正在追赶）时不计时：长距离移动 / 上电对齐不能算故障 */
    timer = 0.0f;
    for (int i = 0; i < 2000; i++) {
        CHECK(ml_pos_fault(0.5f, &timer, 10.0f, 1, 0.00025f) == 0);
    }
    CHECK_NEAR(timer, 0.0f, 0.0f);

    /* 0 = 关闭 */
    timer = 0.0f;
    for (int i = 0; i < 5000; i++) { CHECK(ml_pos_fault(0.0f, &timer, 100.0f, 0, 0.00025f) == 0); }

    /* NaN 误差：不计时（不能因为未初始化就锁故障） */
    timer = 0.0f;
    CHECK(ml_pos_fault(0.5f, &timer, NAN, 0, 0.00025f) == 0);
    CHECK_NEAR(timer, 0.0f, 0.0f);
}

static void test_pll_gains(void)
{
    float kp, ki;

    ml_pll_gains(500.0f, DT25, &kp, &ki);
    CHECK_NEAR(kp, 1000.0f, 1e-3f);            /* kp = 2 * bw */
    CHECK_NEAR(ki, 250000.0f, 1.0f);           /* ki = 0.25 * kp^2 */
    CHECK(kp * DT25 < 1.0f);

    /* 非法带宽退化为默认值 */
    ml_pll_gains(0.0f, DT25, &kp, &ki);
    CHECK_NEAR(kp, 2.0f * ML_PLL_BW_DEFAULT, 1e-3f);

    /* 带宽过大时把 kp 压到 0.5/dt，保证离散稳定 */
    ml_pll_gains(1.0e6f, DT25, &kp, &ki);
    CHECK_NEAR(kp, 0.5f / DT25, 1.0f);
}

static void test_pll_converge(void)
{
    const float cpr = 65536.0f;
    const float speed_counts = 65536.0f;        /* 1 转/秒 */
    float pos = 0.0f, vel = 0.0f, kp, ki;

    ml_pll_gains(500.0f, DT25, &kp, &ki);

    /* 匀速：每拍前进 speed_counts * dt 个计数 */
    for (int i = 0; i < 4000; i++) {
        pos += 0.0f;                             /* 无效，仅为可读性 */
        float count = fmodf(speed_counts * DT25 * (float)(i + 1), cpr);
        ml_pll_step(&pos, &vel, count, cpr, kp, ki, DT25);
    }
    CHECK_NEAR(vel, speed_counts, speed_counts * 0.02f);

    /* 静止：速度必须归零（零速吸附），位置跟住不变的计数 */
    for (int i = 0; i < 4000; i++) {
        float count = fmodf(speed_counts * DT25 * 4000.0f, cpr);
        ml_pll_step(&pos, &vel, count, cpr, kp, ki, DT25);
    }
    CHECK_NEAR(vel, 0.0f, 1e-6f);

    /* 单圈回绕：从 CPR-1 跨到 0 不能产生巨大的相位差 */
    pos = cpr - 1.0f;
    vel = 0.0f;
    for (int i = 0; i < 100; i++) {
        ml_pll_step(&pos, &vel, 0.0f, cpr, kp, ki, DT25);
    }
    CHECK(fabsf(vel) < speed_counts * 0.5f);

    /* 正反转对称 */
    pos = 0.0f;
    vel = 0.0f;
    for (int i = 0; i < 4000; i++) {
        float count = fmodf(cpr + speed_counts * DT25 * (float)(i + 1) * -1.0f, cpr);
        if (count < 0.0f) { count += cpr; }
        ml_pll_step(&pos, &vel, count, cpr, kp, ki, DT25);
    }
    CHECK_NEAR(vel, -speed_counts, speed_counts * 0.02f);
}

static void test_fit_and_inertia(void)
{
    /* 直线 v = a*t + v0 的斜率必须精确复现（这是惯量标定的核心） */
    ml_fit_t fit;
    ml_fit_reset(&fit);
    const float a_true = 45.4f, v0 = -0.3f, dt = 1.0f / 40000.0f;
    for (int i = 0; i < 2000; i++) {
        float t = (float)i * dt;
        ml_fit_add(&fit, t, a_true * t + v0);
    }
    CHECK_NEAR(ml_fit_slope(&fit), a_true, a_true * 0.001f);

    /* 样本不足 → 0，不能让调用方拿到垃圾斜率 */
    ml_fit_reset(&fit);
    ml_fit_add(&fit, 0.0f, 1.0f);
    CHECK_NEAR(ml_fit_slope(&fit), 0.0f, 0.0f);

    /* 惯量反演：J·a = KT·GR·i - c，用两个台阶消掉 c（重力+库仑摩擦）。
     * 台阶电流按"突破电流"自适应放大，所以重关节用大电流（同固件里的做法）。 */
    const float kt = 0.12317f, gr = 7.75f;
    {
        struct { float j, c, i_lo, i_hi; } cases[] = {
            {0.006f, 0.30f, 0.6f, 1.2f},      /* 轻关节：摩擦占 1/2 个台阶 */
            {0.5f,   1.00f, 2.0f, 4.0f},      /* 中等 */
            {3.0f,   1.50f, 4.5f, 7.5f},      /* 重关节：电流也要大 */
        };
        for (unsigned k = 0; k < sizeof(cases) / sizeof(cases[0]); k++) {
            float a_lo = (kt * gr * cases[k].i_lo - cases[k].c) / cases[k].j;
            float a_hi = (kt * gr * cases[k].i_hi - cases[k].c) / cases[k].j;
            float j = 0.0f;
            CHECK(ml_inertia_from_slopes(kt, gr, cases[k].i_lo, a_lo,
                                         cases[k].i_hi, a_hi, &j) == 1);
            CHECK_NEAR(j, cases[k].j, cases[k].j * 0.001f);
        }
    }

    /* 拒收：台阶电流差太小 / 加速度差太小（摩擦没突破）/ KT 或 GR 非法 */
    float j = 0.0f;
    CHECK(ml_inertia_from_slopes(kt, gr, 1.0f, 10.0f, 1.01f, 90.0f, &j) == 0);
    CHECK(ml_inertia_from_slopes(kt, gr, 0.6f, 45.0f, 1.2f, 45.3f, &j) == 0);
    CHECK(ml_inertia_from_slopes(0.0f, gr, 0.6f, 45.0f, 1.2f, 140.0f, &j) == 0);
    CHECK(ml_inertia_from_slopes(kt, 0.0f, 0.6f, 45.0f, 1.2f, 140.0f, &j) == 0);
}

static void test_tune_gains(void)
{
    /* 台架实测参数：J = 0.0026 kg·m²、KT = 0.1255、GR = 7.75 */
    const float j = 0.00261389f, kt = 0.125466f, gr = 7.75f;
    float vg = 0.0f, vig = 0.0f, pg = 0.0f;

    CHECK(ml_tune_gains(j, kt, gr, 450.0f, 1.0f, &vg, &vig, &pg) == 1);
    CHECK_NEAR(vg, j * 450.0f / (kt * gr), 1e-6f);          /* ≈ 1.05 A/(rad/s) */
    CHECK_NEAR(vig, vg * 18.0f, vg * 1e-5f);                /* ω_i = 450/25 = 18 */
    CHECK_NEAR(pg, 15.0f, 1e-6f);                           /* ω_c/30（台架实测 22.5 会过冲） */

    /* 积分拐点夹在 [5, 30] rad/s：ω_c 很小时不跟着掉，很大时不跟着涨 */
    float vg4 = 0.0f, vig4 = 0.0f, pg4 = 0.0f;
    CHECK(ml_tune_gains(j, kt, gr, 50.0f, 1.0f, &vg4, &vig4, &pg4) == 1);
    CHECK_NEAR(vig4, vg4 * 5.0f, vg4 * 1e-5f);
    CHECK_NEAR(pg4, 1.6666666f, 1e-4f);
    CHECK(ml_tune_gains(j, kt, gr, 1200.0f, 1.0f, &vg4, &vig4, &pg4) == 1);
    CHECK_NEAR(vig4, vg4 * 30.0f, vg4 * 1e-5f);
    CHECK_NEAR(pg4, 40.0f, 1e-6f);

    /* margin 只放大速度环，位置环不受影响 */
    float vg2 = 0.0f, vig2 = 0.0f, pg2 = 0.0f;
    CHECK(ml_tune_gains(j, kt, gr, 450.0f, 2.6f, &vg2, &vig2, &pg2) == 1);
    CHECK_NEAR(vg2, vg * 2.6f, vg2 * 1e-5f);
    CHECK_NEAR(vig2, vig * 2.6f, vig2 * 1e-5f);
    CHECK_NEAR(pg2, pg, 1e-6f);

    /* margin 非法按 1 处理，不返回失败 */
    float vg3 = 0.0f;
    CHECK(ml_tune_gains(j, kt, gr, 450.0f, 0.0f, &vg3, &vig, &pg) == 1);
    CHECK_NEAR(vg3, vg, 1e-6f);

    /* 拒收：惯量未标定 / KT/GR/ω_c 非法 */
    CHECK(ml_tune_gains(0.0f, kt, gr, 450.0f, 1.0f, &vg, &vig, &pg) == 0);
    CHECK(ml_tune_gains(j, 0.0f, gr, 450.0f, 1.0f, &vg, &vig, &pg) == 0);
    CHECK(ml_tune_gains(j, kt, 0.0f, 450.0f, 1.0f, &vg, &vig, &pg) == 0);
    CHECK(ml_tune_gains(j, kt, gr, 0.0f, 1.0f, &vg, &vig, &pg) == 0);
}

/* ---- 输入整形：加速/减速分开的斜率限制 ---- */
static void test_slew2(void)
{
    /* 加速用 accel：0 → 1，accel 1000、dt 25 us ⇒ 每拍 0.025 */
    CHECK_NEAR(ml_slew2(0.0f, 1.0f, 1000.0f, 100.0f, DT25), 0.025f, 1e-6f);

    /* 减速用 decel：1 → 0（目标为 0 也算减速），同号收缩 ⇒ 每拍 0.0025 */
    CHECK_NEAR(ml_slew2(1.0f, 0.0f, 1000.0f, 100.0f, DT25), 0.9975f, 1e-6f);
    /* 同号收缩同样走 decel */
    CHECK_NEAR(ml_slew2(1.0f, 0.2f, 1000.0f, 100.0f, DT25), 0.9975f, 1e-6f);

    /* 反向（目标与当前异号）算加速，不受 decel 限制 */
    CHECK_NEAR(ml_slew2(-1.0f, 1.0f, 1000.0f, 100.0f, DT25), -0.975f, 1e-6f);

    /* |target| > |current| 且同号 → 加速 */
    CHECK_NEAR(ml_slew2(0.5f, 1.0f, 1000.0f, 100.0f, DT25), 0.525f, 1e-6f);

    /* decel = 0 ⇒ 退回 accel（老参数含义不变） */
    CHECK_NEAR(ml_slew2(1.0f, 0.0f, 1000.0f, 0.0f, DT25), 0.975f, 1e-6f);

    /* NaN 目标保持当前值 */
    CHECK_NEAR(ml_slew2(0.5f, NAN, 1000.0f, 100.0f, DT25), 0.5f, 0.0f);
}

/* ---- TRAP_TRAJ：规划与求值 ---- */
static void test_trap_plan_eval(void)
{
    ml_trap_t tr;
    float p, v, a;

    /* 长行程（梯形）：0 → 10 rad，vmax 5，a = d = 10
     * 加速 0.5 s 走 1.25 rad，减速同样，匀速 7.5 rad / 5 = 1.5 s */
    memset(&tr, 0, sizeof(tr));
    CHECK(ml_trap_plan(&tr, 10.0f, 0.0f, 0.0f, 5.0f, 10.0f, 10.0f) == 1);
    CHECK_NEAR(tr.ta, 0.5f, 1e-4f);
    CHECK_NEAR(tr.tv, 1.5f, 1e-4f);
    CHECK_NEAR(tr.td, 0.5f, 1e-4f);
    CHECK_NEAR(tr.tf, 2.5f, 1e-4f);

    ml_trap_eval(&tr, 0.0f, &p, &v, &a);
    CHECK_NEAR(p, 0.0f, 1e-5f);
    CHECK_NEAR(a, 10.0f, 1e-5f);
    ml_trap_eval(&tr, 0.5f, &p, &v, &a);       /* 加速段结束：1.25 rad, 5 rad/s */
    CHECK_NEAR(p, 1.25f, 1e-4f);
    CHECK_NEAR(v, 5.0f, 1e-4f);
    ml_trap_eval(&tr, 1.0f, &p, &v, &a);       /* 匀速中：5.0 + 5*0.5 = 3.75 */
    CHECK_NEAR(p, 3.75f, 1e-4f);
    CHECK_NEAR(v, 5.0f, 1e-4f);
    CHECK_NEAR(a, 0.0f, 1e-6f);
    ml_trap_eval(&tr, 2.5f, &p, &v, &a);       /* 结束 */
    CHECK_NEAR(p, 10.0f, 1e-4f);
    CHECK_NEAR(v, 0.0f, 1e-6f);

    /* 短行程：0 → 0.5 rad 到不了 5 rad/s ⇒ 三角形，没有匀速段 */
    memset(&tr, 0, sizeof(tr));
    CHECK(ml_trap_plan(&tr, 0.5f, 0.0f, 0.0f, 5.0f, 10.0f, 10.0f) == 1);
    CHECK_NEAR(tr.tv, 0.0f, 0.0f);
    CHECK(tr.vr < 5.0f && tr.vr > 0.0f);
    ml_trap_eval(&tr, tr.tf, &p, &v, &a);
    CHECK_NEAR(p, 0.5f, 1e-4f);
    CHECK_NEAR(v, 0.0f, 1e-5f);

    /* 反向同样对称 */
    memset(&tr, 0, sizeof(tr));
    CHECK(ml_trap_plan(&tr, -10.0f, 0.0f, 0.0f, 5.0f, 10.0f, 10.0f) == 1);
    ml_trap_eval(&tr, tr.tf, &p, &v, &a);
    CHECK_NEAR(p, -10.0f, 1e-4f);
    CHECK_NEAR(v, 0.0f, 1e-5f);

    /* 起始速度已高于巡航速度：先减速（运动方向为负，所以要正的加速度） */
    memset(&tr, 0, sizeof(tr));
    CHECK(ml_trap_plan(&tr, 0.0f, 10.0f, -5.0f, 2.0f, 10.0f, 10.0f) == 1);
    CHECK(tr.ar > 0.0f);
    ml_trap_eval(&tr, tr.tf, &p, &v, &a);
    CHECK_NEAR(p, 0.0f, 1e-4f);
    CHECK_NEAR(v, 0.0f, 1e-5f);

    /* 非法限值一律拒绝 */
    memset(&tr, 0, sizeof(tr));
    CHECK(ml_trap_plan(&tr, 1.0f, 0.0f, 0.0f, 0.0f, 10.0f, 10.0f) == 0);
    CHECK(ml_trap_plan(&tr, 1.0f, 0.0f, 0.0f, 5.0f, 0.0f, 10.0f) == 0);
    CHECK(ml_trap_plan(&tr, 1.0f, 0.0f, 0.0f, 5.0f, 10.0f, 0.0f) == 0);
}

/* ---- TRAP_TRAJ：按拍推进 ---- */
static void test_trap_step(void)
{
    ml_trap_t tr;
    float p = 0.0f, v = 0.0f;
    const float dt = 1.0f / 4000.0f;
    int steps = 0;
    int moving = 1;
    float vmax_seen = 0.0f;

    memset(&tr, 0, sizeof(tr));
    /* 0 → 2 rad，1 rad/s 巡航，10 rad/s² 加减速：约 2.1 s */
    while (moving && (steps < 40000)) {
        moving = ml_trap_step(&tr, dt, 2.0f, 1.0f, 10.0f, 10.0f, &p, &v);
        if (fabsf(v) > vmax_seen) { vmax_seen = fabsf(v); }
        steps++;
    }
    CHECK_NEAR(p, 2.0f, 1e-5f);                 /* 终点精确 */
    CHECK_NEAR(v, 0.0f, 1e-6f);
    CHECK(vmax_seen <= 1.0f + 1e-4f);           /* 不超巡航速度 */
    CHECK(steps > 8000 && steps < 9000);        /* ≈ 2.1 s * 4000 */

    /* 到位后再调用：停在终点，返回 0，位置不漂 */
    moving = ml_trap_step(&tr, dt, 2.0f, 1.0f, 10.0f, 10.0f, &p, &v);
    CHECK(moving == 0);
    CHECK_NEAR(p, 2.0f, 1e-5f);
    CHECK_NEAR(tr.t, tr.tf, 0.0f);              /* 时间冻结，不会无限增长 */

    /* 目标中途改变：从当前点续规划，不跳变 */
    memset(&tr, 0, sizeof(tr));
    p = 0.0f; v = 0.0f;
    for (int i = 0; i < 100; i++) { ml_trap_step(&tr, dt, 5.0f, 1.0f, 10.0f, 10.0f, &p, &v); }
    float p_before = p;
    CHECK(p > 0.0f && p < 1.0f);
    ml_trap_step(&tr, dt, -1.0f, 1.0f, 10.0f, 10.0f, &p, &v);   /* 立刻反向 */
    CHECK_NEAR(p, p_before, 0.02f);             /* 一拍内不跳 */
    CHECK(tr.xf == -1.0f);

    /* 非法的 vel/accel：退化成直接跟随目标，不卡死 */
    memset(&tr, 0, sizeof(tr));
    p = 0.0f; v = 9.0f;
    moving = ml_trap_step(&tr, dt, 3.0f, 0.0f, 0.0f, 0.0f, &p, &v);
    CHECK(moving == 0);
    CHECK_NEAR(p, 3.0f, 0.0f);
    CHECK_NEAR(v, 0.0f, 0.0f);

    /* 调用方每拍把输出初始化成目标（旧 motion.c 的用法）：轨迹必须从内部
     * 保存的上一拍输出续接，不能把起点误当成终点而让速度/加速度限值失效 */
    memset(&tr, 0, sizeof(tr));
    p = 0.0f; v = 0.0f;
    ml_trap_reset(&tr, p, v);
    vmax_seen = 0.0f;
    moving = 1;
    steps = 0;
    while (moving && (steps < 40000)) {
        float p_out = 2.0f;
        float v_out = 0.0f;
        moving = ml_trap_step(&tr, dt, 2.0f, 1.0f, 10.0f, 10.0f, &p_out, &v_out);
        if (fabsf(v_out) > vmax_seen) { vmax_seen = fabsf(v_out); }
        p = p_out; v = v_out;
        steps++;
    }
    CHECK_NEAR(p, 2.0f, 1e-5f);
    CHECK_NEAR(v, 0.0f, 1e-6f);
    CHECK(vmax_seen > 0.9f && vmax_seen <= 1.0f + 1e-4f);
    CHECK(steps > 8000 && steps < 9000);
}

/* ---- S_CURVE：加加速度受限的位置规划 ---- */
static void test_scurve_rest(void)
{
    ml_scurve_t sc;
    const float dt = 1.0f / 4000.0f;
    const float vmax = 1.0f, amax = 10.0f, dmax = 10.0f, jerk = 1000.0f;
    float p = 0.0f, v = 0.0f;
    float max_v = 0.0f, max_a = 0.0f, da_max = 0.0f, prev_a = 0.0f;
    int steps = 0, moving = 1;

    ml_scurve_reset(&sc, 0.0f, 0.0f);
    /* 0 → 2 rad，1 rad/s 巡航，10 rad/s² 加减速，J = 1000：
     * 加速 0.11 s（走 0.055 rad）→ 匀速 1.89 s → 减速 0.11 s ≈ 2.11 s */
    while (moving && (steps < 40000)) {
        moving = ml_scurve_step(&sc, dt, 2.0f, vmax, amax, dmax, jerk, &p, &v);
        if (fabsf(v) > max_v) { max_v = fabsf(v); }
        if (fabsf(sc.a) > max_a) { max_a = fabsf(sc.a); }
        float da = fabsf(sc.a - prev_a);
        if (da > da_max) { da_max = da; }
        prev_a = sc.a;
        CHECK(p >= -1e-5f && p <= 2.0f + 1e-4f);       /* 单调、不超调 */
        steps++;
    }
    CHECK_NEAR(p, 2.0f, 1e-5f);
    CHECK_NEAR(v, 0.0f, 1e-6f);
    CHECK(max_v <= vmax + 1e-4f);                       /* 不超巡航速度 */
    CHECK(max_a <= amax + 1e-3f);                       /* 不超加速度限值 */
    CHECK(da_max <= jerk * dt * 1.001f + 1e-4f);        /* jerk 不超限 */
    CHECK(steps > 8000 && steps < 9000);                /* ≈ 2.11 s */

    /* 到位后再调用：停在终点，返回 0，位置不漂 */
    moving = ml_scurve_step(&sc, dt, 2.0f, vmax, amax, dmax, jerk, &p, &v);
    CHECK(moving == 0);
    CHECK_NEAR(p, 2.0f, 1e-6f);
    CHECK_NEAR(v, 0.0f, 0.0f);

    /* 反向同样对称 */
    ml_scurve_reset(&sc, 0.0f, 0.0f);
    moving = 1; steps = 0;
    while (moving && (steps < 40000)) {
        moving = ml_scurve_step(&sc, dt, -0.5f, vmax, amax, dmax, jerk, &p, &v);
        steps++;
    }
    CHECK_NEAR(p, -0.5f, 1e-5f);
    CHECK_NEAR(v, 0.0f, 1e-6f);
}

static void test_scurve_triangle_and_limits(void)
{
    ml_scurve_t sc;
    const float dt = 1.0f / 4000.0f;
    float p = 0.0f, v = 0.0f, max_a = 0.0f, max_v = 0.0f;
    int moving = 1, steps = 0;

    /* 短行程：加速段到不了 a_max，是三角加速度的 S 曲线 */
    ml_scurve_reset(&sc, 0.0f, 0.0f);
    while (moving && (steps < 4000)) {
        moving = ml_scurve_step(&sc, dt, 0.001f, 5.0f, 100.0f, 100.0f, 10000.0f, &p, &v);
        if (fabsf(sc.a) > max_a) { max_a = fabsf(sc.a); }
        if (fabsf(v) > max_v) { max_v = fabsf(v); }
        steps++;
    }
    CHECK_NEAR(p, 0.001f, 1e-7f);
    CHECK_NEAR(v, 0.0f, 1e-6f);
    CHECK(max_a > 0.0f && max_a < 100.0f);              /* 没到加速度限值 */
    CHECK(max_v > 0.0f && max_v < 5.0f);

    /* 加减速限值不对称：加速不超 amax，减速不超 dmax */
    float max_pos = 0.0f, max_neg = 0.0f;
    ml_scurve_reset(&sc, 0.0f, 0.0f);
    moving = 1; steps = 0;
    while (moving && (steps < 40000)) {
        moving = ml_scurve_step(&sc, dt, 1.0f, 10.0f, 50.0f, 100.0f, 1000.0f, &p, &v);
        if (sc.a > max_pos) { max_pos = sc.a; }
        if (-sc.a > max_neg) { max_neg = -sc.a; }
        steps++;
    }
    CHECK_NEAR(p, 1.0f, 1e-5f);
    CHECK_NEAR(v, 0.0f, 1e-6f);
    CHECK(max_pos <= 50.0f + 1e-3f);
    CHECK(max_neg <= 100.0f + 1e-3f);
    CHECK(max_pos > 1.0f);                              /* 确实用到了加速度 */

    /* 起始速度方向与目标相反：先减速到 0（继续远离目标），再反转到目标 */
    float p_min = 0.0f;
    ml_scurve_reset(&sc, 0.0f, -2.0f);
    moving = 1; steps = 0;
    while (moving && (steps < 40000)) {
        moving = ml_scurve_step(&sc, dt, 1.0f, 5.0f, 20.0f, 20.0f, 500.0f, &p, &v);
        if (p < p_min) { p_min = p; }
        steps++;
    }
    CHECK_NEAR(p, 1.0f, 1e-5f);
    CHECK_NEAR(v, 0.0f, 1e-6f);
    CHECK(p_min < -0.05f);                              /* 停到 v=0 前会再走一点 */
}

static void test_scurve_retarget_and_edges(void)
{
    ml_scurve_t sc;
    const float dt = 1.0f / 4000.0f;
    float p = 0.0f, v = 0.0f;

    /* 中途把目标改到反方向：从当前状态续规划，位置/速度连续、加速度也连续 */
    ml_scurve_reset(&sc, 0.0f, 0.0f);
    for (int i = 0; i < 200; i++) {
        (void)ml_scurve_step(&sc, dt, 5.0f, 1.0f, 10.0f, 10.0f, 1000.0f, &p, &v);
    }
    float p_before = p, v_before = v;
    CHECK(p_before > 0.0f && p_before < 5.0f);
    CHECK(v_before > 0.0f);
    (void)ml_scurve_step(&sc, dt, -1.0f, 1.0f, 10.0f, 10.0f, 1000.0f, &p, &v);
    CHECK(fabsf(p - p_before) <= 1.0f * dt + 1e-4f);
    CHECK(fabsf(v - v_before) <= 10.0f * dt + 0.5f * 1000.0f * dt * dt + 1e-3f);

    float prev_a = sc.a, da_max = 0.0f;
    int moving = 1, steps = 0;
    while (moving && (steps < 50000)) {
        moving = ml_scurve_step(&sc, dt, -1.0f, 1.0f, 10.0f, 10.0f, 1000.0f, &p, &v);
        float da = fabsf(sc.a - prev_a);
        if (da > da_max) { da_max = da; }
        prev_a = sc.a;
        steps++;
    }
    CHECK_NEAR(p, -1.0f, 1e-5f);
    CHECK_NEAR(v, 0.0f, 1e-6f);
    CHECK(da_max <= 1000.0f * dt * 1.001f + 1e-3f);

    /* 目标更近（剩余距离小于制动距离）：允许滑过目标，但必须回来停准 */
    ml_scurve_reset(&sc, 0.0f, 0.0f);
    for (int i = 0; i < 200; i++) {
        (void)ml_scurve_step(&sc, dt, 5.0f, 1.0f, 10.0f, 10.0f, 1000.0f, &p, &v);
    }
    moving = 1; steps = 0;
    while (moving && (steps < 50000)) {
        moving = ml_scurve_step(&sc, dt, 0.2f, 1.0f, 10.0f, 10.0f, 1000.0f, &p, &v);
        steps++;
    }
    CHECK_NEAR(p, 0.2f, 1e-5f);
    CHECK_NEAR(v, 0.0f, 1e-6f);

    /* NaN 目标：保持当前输出，不污染状态 */
    ml_scurve_reset(&sc, 0.25f, 0.0f);
    moving = ml_scurve_step(&sc, dt, NAN, 5.0f, 10.0f, 10.0f, 1000.0f, &p, &v);
    CHECK(moving == 0);
    CHECK_NEAR(p, 0.25f, 0.0f);
    CHECK_NEAR(v, 0.0f, 0.0f);

    /* 非法限值：退化成直接跟随目标，不卡死（与 TRAP_TRAJ 一致） */
    ml_scurve_reset(&sc, 0.0f, 9.0f);
    moving = ml_scurve_step(&sc, dt, 3.0f, 0.0f, 10.0f, 10.0f, 1000.0f, &p, &v);
    CHECK(moving == 0);
    CHECK_NEAR(p, 3.0f, 0.0f);
    CHECK_NEAR(v, 0.0f, 0.0f);
    ml_scurve_reset(&sc, 0.0f, 0.0f);
    moving = ml_scurve_step(&sc, dt, 3.0f, 5.0f, 10.0f, 10.0f, 0.0f, &p, &v);
    CHECK(moving == 0);
    CHECK_NEAR(p, 3.0f, 0.0f);
    CHECK_NEAR(v, 0.0f, 0.0f);

    /* 位置绝对值很大（输出轴多圈）时仍然连续：每拍位移不超过速度限值 */
    ml_scurve_reset(&sc, 467.0f, 0.0f);
    float prev = 467.0f;
    moving = 1; steps = 0;
    while (moving && (steps < 40000)) {
        moving = ml_scurve_step(&sc, dt, 467.5f, 5.0f, 100.0f, 100.0f, 5000.0f, &p, &v);
        CHECK(fabsf(p - prev) <= 5.0f * dt + 1e-3f);
        prev = p;
        steps++;
    }
    CHECK_NEAR(p, 467.5f, 0.0f);
    CHECK_NEAR(v, 0.0f, 0.0f);
}

static void test_scurve_solver(void)
{
    /* 峰值速度求解器：解出的 vp 必须让 accel+decel 距离和等于目标距离 */
    const float jerks[] = {100.0f, 1000.0f, 5000.0f};
    const float accs[] = {10.0f, 50.0f, 200.0f};
    const float decs[] = {10.0f, 50.0f, 200.0f};
    const float vmaxs[] = {1.0f, 20.0f};
    for (unsigned ji = 0; ji < sizeof(jerks) / sizeof(jerks[0]); ji++) {
        for (unsigned ai = 0; ai < sizeof(accs) / sizeof(accs[0]); ai++) {
            for (unsigned di = 0; di < sizeof(decs) / sizeof(decs[0]); di++) {
                for (unsigned vi = 0; vi < sizeof(vmaxs) / sizeof(vmaxs[0]); vi++) {
                    const float jerk = jerks[ji], amax = accs[ai];
                    const float dmax = decs[di], vmax = vmaxs[vi];
                    for (int k = 0; k < 200; k++) {
                        float D = 0.001f + 0.01f * (float)((k * 37) % 200);
                        float v0 = 0.0f;
                        if ((k % 3) == 1) { v0 = 0.01f * (float)((k * 13) % 50); }
                        if (v0 > vmax) { v0 = vmax; }
                        float f0 = ml_sc_trans_dist(0.0f, v0, dmax, jerk);
                        float fmax = ml_sc_trans_dist(v0, vmax, amax, jerk)
                                   + ml_sc_trans_dist(0.0f, vmax, dmax, jerk);
                        if (!(D >= f0) || !(D < fmax)) { continue; }
                        float vp = ml_sc_solve_peak(D, v0, vmax, amax, dmax, jerk);
                        float f = ml_sc_trans_dist(v0, vp, amax, jerk)
                                + ml_sc_trans_dist(0.0f, vp, dmax, jerk);
                        CHECK(vp >= v0 - 1e-5f && vp <= vmax + 1e-5f);
                        if (fabsf(f - D) > 1e-4f * (1.0f + D) + 1e-4f) {
                            printf("solver miss: J=%g a=%g d=%g vmax=%g v0=%g D=%g vp=%g f=%g\n",
                                   jerk, amax, dmax, vmax, v0, D, vp, f);
                        }
                        CHECK(fabsf(f - D) <= 1e-4f * (1.0f + D) + 1e-4f);
                    }
                }
            }
        }
    }

    /* 低 jerk + 起始速度接近根：旧 4 次牛顿迭代会停在 3.03（正确约 2.87），
     * 终点会差 0.4 rad；这里直接锁住求解器精度。 */
    {
        const float D = 1.6401f, v0 = 2.801764f, vmax = 12.4695f;
        const float amax = 197.755f, dmax = 192.526f, jerk = 15.0381f;
        float vp = ml_sc_solve_peak(D, v0, vmax, amax, dmax, jerk);
        float f = ml_sc_trans_dist(v0, vp, amax, jerk)
                + ml_sc_trans_dist(0.0f, vp, dmax, jerk);
        CHECK(fabsf(f - D) <= 1e-4f * (1.0f + D) + 1e-4f);
    }
}

static void test_scurve_precision_and_low_jerk(void)
{
    ml_scurve_t sc;
    const float dt = 0.00025f;
    float p = 0.0f, v = 0.0f;

    /* 改目标时带非零起始加速度（pre-ramp）：求解器必须收敛到正确峰值速度，
     * 否则终点差 0.4 rad、收尾 snap 跳变。 */
    ml_scurve_reset(&sc, -275.079f, 2.08806f);
    sc.a = 4.63309f;
    float prev = -275.079f, max_dp = 0.0f, max_v = 0.0f, max_a = 0.0f;
    int moving = 1, steps = 0;
    while (moving && (steps < 100000)) {
        moving = ml_scurve_step(&sc, dt, -272.649f, 12.4695f, 197.755f,
                                192.526f, 15.0381f, &p, &v);
        if (fabsf(p - prev) > max_dp) { max_dp = fabsf(p - prev); }
        if (fabsf(v) > max_v) { max_v = fabsf(v); }
        if (fabsf(sc.a) > max_a) { max_a = fabsf(sc.a); }
        prev = p;
        steps++;
    }
    CHECK_NEAR(p, -272.649f, 2e-4f);
    CHECK_NEAR(v, 0.0f, 1e-5f);
    CHECK(max_dp < 0.02f);          /* 旧求解器 bug 在收尾跳 ~0.44 rad */
    CHECK(max_v < 15.0f);
    CHECK(max_a < 200.0f);

    /* 大绝对位置（221 rad）+ 低速长匀速（4.3 s）：逐拍累加位置会因 float32
     * 舍入漂移约 0.11 rad；按段起点解析求值后收尾跳变应只有 ULP 量级。 */
    ml_scurve_reset(&sc, 221.532f, 0.0f);
    prev = 221.532f;
    max_dp = 0.0f;
    moving = 1;
    steps = 0;
    while (moving && (steps < 100000)) {
        moving = ml_scurve_step(&sc, dt, 223.532f, 0.461942f, 111.424f,
                                185.703f, 4104.88f, &p, &v);
        if (fabsf(p - prev) > max_dp) { max_dp = fabsf(p - prev); }
        prev = p;
        steps++;
    }
    CHECK_NEAR(p, 223.532f, 2e-4f);
    CHECK_NEAR(v, 0.0f, 1e-5f);
    CHECK(max_dp < 0.002f);         /* 旧实现收尾跳约 0.11 rad */
}

/* ---- POS_FILTER：二阶跟踪滤波 ---- */
static void test_posf(void)
{
    ml_posf_t f;
    float p = 0.0f, v = 0.0f;
    const float dt = 1.0f / 4000.0f;

    memset(&f, 0, sizeof(f));
    ml_posf_reset(&f, 0.0f, 0.0f);

    /* 目标阶跃 1 rad：位置单调逼近、速度先升后落、稳态无超调 */
    float p_prev = 0.0f;
    int converged = -1;
    for (int i = 0; i < 20000; i++) {
        ml_posf_step(&f, 1.0f, 0.0f, 10.0f, dt, &p, &v);
        CHECK(p >= p_prev - 1e-6f);             /* 临界阻尼不应过冲 */
        p_prev = p;
        if ((converged < 0) && (fabsf(p - 1.0f) < 1e-3f)) { converged = i; }
    }
    CHECK_NEAR(p, 1.0f, 1e-3f);
    CHECK_NEAR(v, 0.0f, 1e-3f);
    CHECK(converged > 0 && converged < 8000);   /* bw = 10 rad/s ⇒ 约 0.5 s 收敛 */

    /* 带宽过大时自动压低增益，不能发散 */
    memset(&f, 0, sizeof(f));
    ml_posf_reset(&f, 0.0f, 0.0f);
    for (int i = 0; i < 20000; i++) { ml_posf_step(&f, 1.0f, 0.0f, 100000.0f, dt, &p, &v); }
    CHECK(isfinite(p) && fabsf(p - 1.0f) < 0.05f);

    /* NaN 目标：保持当前值 */
    memset(&f, 0, sizeof(f));
    ml_posf_reset(&f, 0.25f, 0.0f);
    ml_posf_step(&f, NAN, 0.0f, 10.0f, dt, &p, &v);
    CHECK_NEAR(p, 0.25f, 1e-6f);
}

/* ---- 专用限值与轨迹上限的选择规则 ---- */
static void test_limits(void)
{
    /* ml_limit_or：>0 用覆盖值，0/负数/NaN 都退回 fallback */
    CHECK_NEAR(ml_limit_or(15.0f, 50.0f), 15.0f, 0.0f);
    CHECK_NEAR(ml_limit_or(0.0f, 50.0f), 50.0f, 0.0f);
    CHECK_NEAR(ml_limit_or(-3.0f, 50.0f), 50.0f, 0.0f);
    CHECK_NEAR(ml_limit_or(NAN, 50.0f), 50.0f, 0.0f);

    /* ml_trap_vel：未配置用运行期限速；配置更严格时取配置；更宽松时仍取运行期 */
    CHECK_NEAR(ml_trap_vel(0.0f, 65.0f), 65.0f, 0.0f);
    CHECK_NEAR(ml_trap_vel(5.0f, 65.0f), 5.0f, 0.0f);
    CHECK_NEAR(ml_trap_vel(100.0f, 65.0f), 65.0f, 0.0f);
    CHECK_NEAR(ml_trap_vel(-1.0f, 65.0f), 65.0f, 0.0f);

    /* VEL_RAMP 的两种配置：只配 accel/decel（默认）与配了 vel_ramp_rate（对称） */
    const float dt = 1.0f / 8000.0f;
    float v = 0.0f;
    v = ml_slew2(v, 10.0f, ml_limit_or(0.0f, 50.0f), ml_limit_or(0.0f, 50.0f), dt);
    CHECK_NEAR(v, 50.0f * dt, 1e-6f);                 /* 50 rad/s² */
    v = 0.0f;
    v = ml_slew2(v, 10.0f, ml_limit_or(15.0f, 50.0f), ml_limit_or(15.0f, 50.0f), dt);
    CHECK_NEAR(v, 15.0f * dt, 1e-6f);                 /* 15 rad/s²，加速与减速对称 */

    /* 减速同样走 vel_ramp_rate */
    v = ml_slew2(1.0f, 0.0f, ml_limit_or(15.0f, 50.0f), ml_limit_or(15.0f, 50.0f), dt);
    CHECK_NEAR(v, 1.0f - 15.0f * dt, 1e-6f);
}

/* 自适应窗口最小二乘测速：增量维护的 a/b 必须与直接拟合逐位一致（同一运算
 * 顺序下），窗口加长/缩短/滑动的每一步都不能破坏它。 */
/* 对照实现：不做增量维护，**直接**按定义把 y[0] 当参考点算一遍，
 * 用来验证 ml_ls_slope 的增量维护没有漂移 */
static float direct_ls_slope(const int32_t *y, int m, float dt)
{
    /* 令 p[0] = 0，p[i] = -Σ_{k<i} y[k] */
    double si = 0.0, sp = 0.0, sii = 0.0, sip = 0.0;
    double p = 0.0;
    for (int i = 0; i < m; i++) {
        si += i; sp += p; sii += (double)i * i; sip += (double)i * p;
        p -= (double)y[i];
    }
    double den = (double)m * sii - si * si;
    double slope = ((double)m * sip - si * sp) / den;   /* dp/di，i 为采样序号 */
    return (float)(-slope / dt);                        /* v = -dp/dt */
}

static void test_ls_estimator(void)
{
    const float dt = 10.0f * DT25;   /* 10 拍 × 25 us = 0.25 ms 窗口 */
    ml_ls_t s;
    int32_t ring[16];
    int head = 0, fill = 0;
    uint32_t seed = 12345u;

    ml_ls_reset(&s);

    /* 1) 匀速段：1 count/拍 = 4000 counts/s */
    for (int i = 0; i < 48; i++) {
        int32_t y = 1;
        head = (head + 1) % 16; ring[head] = y;
        if (fill < 16) fill++;
        if (fill < 2) continue;

        if (s.m < 2) { ml_ls_slide(&s, y, 0); s.m++; }
        else if (s.m < fill) { ml_ls_slide(&s, y, ring[(head - s.m + 16) % 16]); }
        else if (s.m < 15) { ml_ls_slide(&s, y, 0); s.m++; }
        else { ml_ls_slide(&s, y, ring[(head - s.m + 16) % 16]); }
        while (s.m < 6 && s.m < fill) { ml_ls_grow(&s, ring[(head - s.m + 16) % 16]); }

        int32_t ref[16];
        int64_t sa = 0, sb = 0, sc = 0;
        for (int j = 0; j < s.m; j++) {
            ref[j] = ring[(head - j + 16) % 16];
            sa += ref[j]; sb += (int64_t)j * ref[j]; sc += (int64_t)j * j * ref[j];
        }
        CHECK(s.a == sa);
        CHECK(s.b == sb);
        CHECK(s.c == sc);
        CHECK_NEAR(ml_ls_slope(&s, dt), direct_ls_slope(ref, s.m, dt),
                   1e-5f * fabsf(direct_ls_slope(ref, s.m, dt)) + 1e-3f);
    }
    CHECK_NEAR(ml_ls_slope(&s, dt), 4000.0f, 0.01f);

    /* 2) 随机数据 + 随机改窗长，每一步都要与直接拟合一致 */
    int mismatches = 0;
    for (int i = 0; i < 500; i++) {
        seed = seed * 1664525u + 1013904223u;
        int32_t y = (int32_t)((seed >> 16) & 0x7FF) + (int32_t)(i & 7);
        head = (head + 1) % 16; ring[head] = y;
        if (fill < 16) fill++;

        if (s.m < 2) { ml_ls_slide(&s, y, 0); s.m++; }
        else if (s.m < fill) { ml_ls_slide(&s, y, ring[(head - s.m + 16) % 16]); }
        else if (s.m < 15) { ml_ls_slide(&s, y, 0); s.m++; }
        else { ml_ls_slide(&s, y, ring[(head - s.m + 16) % 16]); }

        int target = 2 + (int)((seed >> 8) % 11u);
        if (target > fill) target = fill;
        if (target > 15) target = 15;
        while ((s.m > target) && (s.m > 2)) { ml_ls_shrink(&s, ring[(head - s.m + 1 + 16) % 16]); }
        while ((s.m < target) && (s.m < fill)) { ml_ls_grow(&s, ring[(head - s.m + 16) % 16]); }

        int32_t ref[16];
        int64_t sa = 0, sb = 0, sc = 0;
        for (int j = 0; j < s.m; j++) {
            ref[j] = ring[(head - j + 16) % 16];
            sa += ref[j]; sb += (int64_t)j * ref[j]; sc += (int64_t)j * j * ref[j];
        }
        if ((s.a != sa) || (s.b != sb) || (s.c != sc)) { mismatches++; }
        if (s.m >= 2) {
            CHECK_NEAR(ml_ls_slope(&s, dt), direct_ls_slope(ref, s.m, dt),
                       1e-5f * fabsf(direct_ls_slope(ref, s.m, dt)) + 1.0f);
        }
    }
    CHECK(mismatches == 0);

    /* 3) 计数不变 -> 斜率精确为 0（PLL 做不到）*/
    ml_ls_reset(&s);
    fill = 0;
    head = 0;
    for (int i = 0; i < 12; i++) {
        head = (head + 1) % 16;
        ring[head] = 0;
        if (fill < 16) fill++;
        if (fill < 2) continue;
        if (s.m < 2) { ml_ls_slide(&s, 0, 0); s.m++; }
        else if (s.m < fill) { ml_ls_slide(&s, 0, ring[(head - s.m + 16) % 16]); }
        else if (s.m < 15) { ml_ls_slide(&s, 0, 0); s.m++; }
        else { ml_ls_slide(&s, 0, ring[(head - s.m + 16) % 16]); }
        while (s.m < 5 && s.m < fill) { ml_ls_grow(&s, ring[(head - s.m + 16) % 16]); }
    }
    CHECK_NEAR(ml_ls_slope(&s, dt), 0.0f, 0.0f);

    /* 4) 窗口随速度自适应，且始终落在 [2, m_max] */
    CHECK_NEAR((float)ml_ls_window(1.0e6f, dt, 1.36f, 0.004f, 512), 2.0f, 1.0f);
    CHECK(ml_ls_window(1.0e4f, dt, 1.36f, 0.004f, 512) > 40);
    CHECK(ml_ls_window(1.0e4f, dt, 1.36f, 0.004f, 512) < 90);
    CHECK(ml_ls_window(0.0f, dt, 1.36f, 0.004f, 512) == 512);
    CHECK(ml_ls_window(1.0e6f, dt, 1.36f, 0.004f, 7) <= 7);

    /* 5) 滞后增益修正：小滞后不衰减，大滞后压到 0.02 */
    CHECK_NEAR(ml_lag_gain_scale(450.0f, 0.0f), 1.0f, 0.0f);
    CHECK_NEAR(ml_lag_gain_scale(450.0f, 0.0005f), 1.0f, 0.0f);
    CHECK(ml_lag_gain_scale(450.0f, 0.010f) < 0.2f);
    CHECK(ml_lag_gain_scale(450.0f, 10.0f) >= 0.02f);
    CHECK(ml_ls_lag(10, dt) > ml_ls_lag(2, dt));
}

static void test_fast_pow(void)
{
    /* 快速 x^(2/3) 相对 libm powf 的误差 <3%（扫整个速度量级） */
    for (float x = 1.0e-6f; x < 1.0e9f; x *= 1.7f) {
        float a = ml_pow_two_thirds(x);
        float b = powf(x, 2.0f / 3.0f);
        CHECK(fabsf(a - b) <= 0.03f * b);
    }
    {
        const float xs[] = {0.5f, 0.9f, 1.0f, 1.4142136f, 2.0f};
        for (unsigned i = 0; i < sizeof(xs) / sizeof(xs[0]); i++) {
            float a = ml_pow_two_thirds(xs[i]);
            float b = powf(xs[i], 2.0f / 3.0f);
            CHECK(fabsf(a - b) <= 0.01f * b);
        }
        CHECK_NEAR(ml_pow_two_thirds(0.0f), 0.0f, 0.0f);
    }
    /* 用"精确 powf 反解"的参考值比对：允许 25% 偏差，且下限留 20% 余量 */
    const float dt = 10.0f * DT25;
    for (float v = 1.0e2f; v < 1.0e7f; v *= 1.3f) {
        int m = ml_ls_window(v, dt, 1.36f, 0.05f, 1023);
        float need = 3.4641016f * 1.36f / (0.05f * v * dt);
        int ref = (int)(powf(need, 2.0f / 3.0f) + 0.5f);
        if (ref < 2) { ref = 2; }
        if (ref > 1023) { ref = 1023; }
        CHECK_NEAR((float)m, (float)ref, 0.25f * (float)ref + 1.0f);
    }
}

static void test_friction_ff(void)
{
    /* 纯粘滞 */
    CHECK_NEAR(ml_friction_ff(0.0f, 0.01f, 0.02f, 2.0f), 0.02f, 1e-7f);
    /* 纯库仑：饱和区取符号，零速为零，过零线性 */
    CHECK_NEAR(ml_friction_ff(0.1f, 0.0f, 0.02f, 0.5f), 0.1f, 1e-7f);
    CHECK_NEAR(ml_friction_ff(0.1f, 0.0f, 0.02f, -0.5f), -0.1f, 1e-7f);
    CHECK_NEAR(ml_friction_ff(0.1f, 0.0f, 0.02f, 0.0f), 0.0f, 1e-7f);
    CHECK_NEAR(ml_friction_ff(0.1f, 0.0f, 0.02f, 0.01f), 0.05f, 1e-6f);
    /* eps <= 0：退化成硬符号 */
    CHECK_NEAR(ml_friction_ff(0.1f, 0.0f, 0.0f, 0.001f), 0.1f, 1e-7f);
    /* NaN 输入不能污染电流环 */
    CHECK_NEAR(ml_friction_ff(0.1f, 0.01f, 0.02f, NAN), 0.0f, 0.0f);
}

static void test_ls_high_speed_grow(void)
{
    /* 高速启动：窗口从 0 长到 1023，每块 ~6000 counts。b 到 m²/2·y ≈ 3.1e9，
     * 超过 int32 —— 这就是台架上"静止精确为 0、一转起来测速恒为 0"的根因。 */
    enum { NN = 1024 };
    static int32_t ring[NN];
    const float dt = 10.0f * DT25;
    ml_ls_t s;
    int head = 0, fill = 0, m_max = NN - 1;
    ml_ls_reset(&s);

    for (int i = 0; i < 1200; i++) {
        int32_t y = 6000 + (i % 5);
        head = (head + 1) % NN; ring[head] = y;
        if (fill < NN) fill++;

        if (s.m < 2) { ml_ls_slide(&s, y, 0); s.m++; }
        else if (s.m < fill) { ml_ls_slide(&s, y, ring[(head - s.m + NN) % NN]); }
        else if (s.m < m_max) { ml_ls_slide(&s, y, 0); s.m++; }
        else { ml_ls_slide(&s, y, ring[(head - s.m + NN) % NN]); }

        if (i > 60) { while (s.m < m_max && s.m < fill) { ml_ls_grow(&s, ring[(head - s.m + NN) % NN]); } }

        int64_t sa = 0, sb = 0, sc = 0;
        int32_t ref[NN];
        for (int j = 0; j < s.m; j++) {
            ref[j] = ring[(head - j + NN) % NN];
            sa += ref[j]; sb += (int64_t)j * ref[j]; sc += (int64_t)j * j * ref[j];
        }
        CHECK(s.a == sa);
        CHECK(s.b == sb);
        CHECK(s.c == sc);
        if (s.m >= 2) {
            CHECK_NEAR(ml_ls_slope(&s, dt), direct_ls_slope(ref, s.m, dt),
                       1e-4f * fabsf(direct_ls_slope(ref, s.m, dt)) + 1.0f);
        }
    }
    CHECK(s.m == m_max);
    CHECK(s.b > 2000000000LL);      /* 确认真的越过了 int32 的界 */
}

int main(void)
{
    test_clamp();
    test_slew();
    test_vel_pi();
    test_pos_p();
    test_pos_fault();
    test_pll_gains();
    test_pll_converge();
    test_fit_and_inertia();
    test_tune_gains();
    test_slew2();
    test_limits();
    test_trap_plan_eval();
    test_trap_step();
    test_scurve_rest();
    test_scurve_triangle_and_limits();
    test_scurve_retarget_and_edges();
    test_scurve_solver();
    test_scurve_precision_and_low_jerk();
    test_posf();
    test_ls_estimator();
    test_ls_high_speed_grow();
    test_fast_pow();
    test_friction_ff();

    if (failures == 0) {
        printf("test_motion_law: all tests passed\n");
        return 0;
    }
    printf("test_motion_law: %d failure(s)\n", failures);
    return 1;
}
