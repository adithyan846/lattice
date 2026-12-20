/***********************************************************************************
 * FILE ID         : test_pid.c
 * PROJECT         : LATTICE - ARIES V3
 * DESCRIPTION     : Host test of control/pid.c (rate PID, fixed point)
 ***********************************************************************************/
#include "test.h"
#include "pid.h"

#define DT  F16(0.002)          /* 500 Hz */

static pid_params_t f450(void)
{
    pid_params_t p = {
        .kp = PID_GAIN(0.0012), .ki = PID_GAIN(0.0012), .kd = PID_GAIN(0.000021),
        .i_limit = F16(0.25), .out_limit = F16(0.5), .dterm_cutoff_hz = F16(15.0),
    };
    return p;
}

static double fx(fix16_t v) { return v / 65536.0; }

static void test_p_only(void)
{
    pid_params_t p = f450(); p.ki = 0; p.kd = 0;
    pid_ctrl_t c; pid_init(&c, &p, DT);
    fix16_t out = pid_update(&c, F16(100.0), 0, DT);     /* 100 dps error */
    CHECK(fx(out) > 0.1199 && fx(out) < 0.1201);         /* 0.0012 * 100 */
    out = pid_update(&c, 0, F16(100.0), DT);
    CHECK(fx(out) < -0.1199 && fx(out) > -0.1201);
}

static void test_output_clamped(void)
{
    pid_params_t p = f450();
    pid_ctrl_t c; pid_init(&c, &p, DT);
    fix16_t out = pid_update(&c, F16(2000.0), 0, DT);
    CHECK_EQ(out, F16(0.5));
    out = pid_update(&c, F16(-2000.0), F16(2000.0), DT);
    CHECK_EQ(out, -F16(0.5));
}

static void test_i_term_limit(void)
{
    pid_params_t p = f450(); p.kp = 0; p.kd = 0;
    pid_ctrl_t c; pid_init(&c, &p, DT);
    for (int i = 0; i < 100000; i++)
        pid_update(&c, F16(50.0), 0, DT);                /* long steady error */
    CHECK(fx(c.i_term) <= 0.2501);                       /* IMAX bounds the I output */
    CHECK(fx(c.i_term) >= 0.2490);
}

static void test_no_windup_when_saturated(void)
{
    pid_params_t p = f450(); p.kp = PID_GAIN(0.01);      /* P alone saturates */
    pid_ctrl_t c; pid_init(&c, &p, DT);
    for (int i = 0; i < 5000; i++)
        pid_update(&c, F16(500.0), 0, DT);
    CHECK_EQ(c.integral, 0);                             /* did not grow into the clamp */
}

static void test_d_on_measurement_filtered(void)
{
    pid_params_t p = f450(); p.kp = 0; p.ki = 0;
    pid_ctrl_t c; pid_init(&c, &p, DT);
    pid_update(&c, 0, 0, DT);
    /* setpoint step: no derivative kick (D works on the measurement) */
    fix16_t out = pid_update(&c, F16(200.0), 0, DT);
    CHECK_EQ(out, 0);
    /* measurement step: D opposes it, smoothed by the 15 Hz PT1 */
    fix16_t first = pid_update(&c, 0, F16(10.0), DT);
    CHECK(first < 0);
    CHECK(fx(first) > -0.05);                            /* PT1 15 Hz: ~0.017, raw kick would be 0.105 */
    for (int i = 0; i < 20; i++)
        pid_update(&c, 0, F16(10.0), DT);
    CHECK(fx(c.d_term) > -0.01 && fx(c.d_term) <= 0);    /* decays once the measurement is steady */
}

static void test_set_params_keeps_i_output(void)
{
    pid_params_t p = f450(); p.kp = 0; p.kd = 0;
    pid_ctrl_t c; pid_init(&c, &p, DT);
    for (int i = 0; i < 2000; i++) pid_update(&c, F16(20.0), 0, DT);
    fix16_t i_out = c.i_term;
    p.ki = PID_GAIN(0.0024);                             /* double ki in flight */
    pid_set_params(&c, &p, DT);
    fix16_t out = pid_update(&c, 0, 0, DT);              /* zero error: only I left */
    CHECK(fx(out) > fx(i_out) - 0.001 && fx(out) < fx(i_out) + 0.001);  /* no jump */
    p.ki = 0;
    pid_set_params(&c, &p, DT);
    CHECK_EQ(c.integral, 0);
}

int main(void)
{
    RUN(test_p_only);
    RUN(test_output_clamped);
    RUN(test_i_term_limit);
    RUN(test_no_windup_when_saturated);
    RUN(test_d_on_measurement_filtered);
    RUN(test_set_params_keeps_i_output);
    TEST_MAIN_END();
}
