/***********************************************************************************
 * FILE ID         : test_alt_hold.c
 * PROJECT         : LATTICE - ARIES V3
 * DESCRIPTION     : Host test of control/alt_hold.c (barometer altitude estimator
 *                   and throttle-based altitude hold controller)
 ***********************************************************************************/
#include "test.h"
#include "fix16.h"
#include "alt_hold.h"

static alt_hold_config_t default_cfg(void)
{
    alt_hold_config_t cfg =
    {
        .pos_p   = F16(0.30),
        .vel_p   = F16(0.0009),
        .vel_i   = F16(0.0002),
        .max_vs  = F16(100.0),
        .min_thr = F16(0.15),
        .max_thr = F16(0.85),
    };
    return cfg;
}

static fix16_t dt_20hz(void)
{
    return fix16_div(FIX16_ONE, F16(20.0));
}

static void test_estimator_init_and_reset(void)
{
    alt_hold_config_t cfg = default_cfg();
    alt_hold_t ah;
    alt_hold_init(&ah, &cfg);

    CHECK(!alt_hold_has_altitude(&ah));
    CHECK(!alt_hold_engage(&ah, F16(0.5)));
    CHECK_EQ(alt_hold_altitude_cm(&ah), 0);

    alt_hold_estimator_update(&ah, 5000, dt_20hz());
    CHECK(alt_hold_has_altitude(&ah));
    CHECK_EQ(alt_hold_altitude_cm(&ah), 5000);
    CHECK(alt_hold_vertical_speed_cm_s(&ah) == 0);

    alt_hold_estimator_reset(&ah);
    CHECK(!alt_hold_has_altitude(&ah));
}

static void test_estimator_tracks_climb(void)
{
    alt_hold_config_t cfg = default_cfg();
    alt_hold_t ah;
    alt_hold_init(&ah, &cfg);

    fix16_t dt = dt_20hz();
    alt_hold_estimator_update(&ah, 5000, dt);

    /* 10 cm/s climb sampled at 20 Hz: 0.5 cm per sample. */
    for (int i = 1; i <= 400; i++)
        alt_hold_estimator_update(&ah, 5000 + i / 2, dt);

    int32_t est = alt_hold_altitude_cm(&ah);
    fix16_t vs = alt_hold_vertical_speed_cm_s(&ah);

    CHECK(est >= 5200 - 20 && est <= 5200 + 20);
    CHECK(vs >= F16(5.0) && vs <= F16(15.0));
}

static void test_estimator_rejects_jump(void)
{
    alt_hold_config_t cfg = default_cfg();
    alt_hold_t ah;
    alt_hold_init(&ah, &cfg);

    fix16_t dt = dt_20hz();
    alt_hold_estimator_update(&ah, 5000, dt);
    alt_hold_estimator_update(&ah, 5000, dt);

    /* A single 450 m jump is clamped to the 100 m residual limit * alpha. */
    alt_hold_estimator_update(&ah, 50000, dt);

    int32_t est = alt_hold_altitude_cm(&ah);
    CHECK(est >= 5000 + 3300 && est <= 5000 + 3700);
    CHECK(alt_hold_vertical_speed_cm_s(&ah) <= F16(2000.0));
}

static void test_negative_altitude_rounding(void)
{
    alt_hold_config_t cfg = default_cfg();
    alt_hold_t ah;
    alt_hold_init(&ah, &cfg);

    fix16_t dt = dt_20hz();
    alt_hold_estimator_update(&ah, -1234, dt);
    alt_hold_estimator_update(&ah, -1234, dt);
    CHECK_EQ(alt_hold_altitude_cm(&ah), -1234);
}

static void test_engage_and_neutral_hold(void)
{
    alt_hold_config_t cfg = default_cfg();
    alt_hold_t ah;
    alt_hold_init(&ah, &cfg);

    fix16_t dt = dt_20hz();
    alt_hold_estimator_update(&ah, 5000, dt);
    alt_hold_estimator_update(&ah, 5000, dt);

    CHECK(alt_hold_engage(&ah, F16(0.5)));
    CHECK(alt_hold_is_engaged(&ah));
    CHECK_EQ(alt_hold_target_cm(&ah), 5000);
    CHECK(alt_hold_output_throttle(&ah) == F16(0.5));

    fix16_t out = alt_hold_update(&ah, F16(0.5), dt);
    CHECK(out == F16(0.5));
    CHECK_EQ(alt_hold_target_cm(&ah), 5000);
    CHECK(alt_hold_vs_target_cm_s(&ah) == 0);

    alt_hold_disengage(&ah);
    CHECK(!alt_hold_is_engaged(&ah));
    CHECK(alt_hold_update(&ah, F16(0.5), dt) == 0);
}

static void test_target_integrates_from_stick(void)
{
    alt_hold_config_t cfg = default_cfg();
    alt_hold_t ah;
    alt_hold_init(&ah, &cfg);

    fix16_t dt = dt_20hz();
    alt_hold_estimator_update(&ah, 5000, dt);
    alt_hold_estimator_update(&ah, 5000, dt);
    CHECK(alt_hold_engage(&ah, F16(0.5)));

    /* +0.3 stick deviation * 100 cm/s * 1 s = +30 cm. */
    fix16_t dt1 = F16(0.1);
    for (int i = 0; i < 10; i++)
        (void)alt_hold_update(&ah, F16(0.8), dt1);
    CHECK(alt_hold_target_cm(&ah) >= 5029 && alt_hold_target_cm(&ah) <= 5031);

    /* -0.3 deviation for 1 s brings it back to the engage altitude. */
    for (int i = 0; i < 10; i++)
        (void)alt_hold_update(&ah, F16(0.2), dt1);
    CHECK(alt_hold_target_cm(&ah) >= 4999 && alt_hold_target_cm(&ah) <= 5001);

    /* Return to neutral holds the target. */
    int32_t held = alt_hold_target_cm(&ah);
    for (int i = 0; i < 10; i++)
        (void)alt_hold_update(&ah, F16(0.5), dt1);
    CHECK_EQ(alt_hold_target_cm(&ah), held);
}

static void test_target_range_clamp(void)
{
    alt_hold_config_t cfg = default_cfg();
    alt_hold_t ah;
    alt_hold_init(&ah, &cfg);

    fix16_t dt = dt_20hz();
    alt_hold_estimator_update(&ah, 5000, dt);
    alt_hold_estimator_update(&ah, 5000, dt);
    CHECK(alt_hold_engage(&ah, F16(0.5)));

    fix16_t dt1 = F16(0.1);
    for (int i = 0; i < 3000; i++)
        (void)alt_hold_update(&ah, F16(1.0), dt1);

    CHECK_EQ(alt_hold_target_cm(&ah), 15000);
}

static void test_output_clamps(void)
{
    alt_hold_config_t cfg = default_cfg();
    cfg.vel_p = F16(1.0);       /* deliberately huge: force saturation */
    cfg.vel_i = 0;
    alt_hold_t ah;
    alt_hold_init(&ah, &cfg);

    fix16_t dt = dt_20hz();
    alt_hold_estimator_update(&ah, 5000, dt);
    alt_hold_estimator_update(&ah, 5000, dt);
    CHECK(alt_hold_engage(&ah, F16(0.5)));

    fix16_t dt1 = F16(0.1);
    (void)alt_hold_update(&ah, F16(1.0), dt1);
    CHECK_EQ(alt_hold_output_throttle(&ah), cfg.max_thr);

    for (int i = 0; i < 10; i++)
        (void)alt_hold_update(&ah, F16(0.0), dt1);
    CHECK_EQ(alt_hold_output_throttle(&ah), cfg.min_thr);
}

static void test_integral_anti_windup(void)
{
    alt_hold_config_t cfg = default_cfg();
    cfg.vel_p = 0;
    cfg.vel_i = F16(0.001);
    cfg.max_thr = F16(0.55);
    alt_hold_t ah;
    alt_hold_init(&ah, &cfg);

    fix16_t dt = dt_20hz();
    alt_hold_estimator_update(&ah, 5000, dt);
    alt_hold_estimator_update(&ah, 5000, dt);
    CHECK(alt_hold_engage(&ah, F16(0.5)));

    fix16_t dt1 = F16(0.1);
    for (int i = 0; i < 200; i++)
        (void)alt_hold_update(&ah, F16(1.0), dt1);

    /* Pushing against max_thr with a positive error freezes I near the
     * overshoot point instead of winding up to the 0.25 I limit. */
    fix16_t i_after = ah.i_term;
    fix16_t out_after = alt_hold_output_throttle(&ah);
    CHECK(i_after > 0);
    CHECK(i_after < F16(0.08));
    CHECK(out_after <= cfg.max_thr);
    CHECK(out_after >= F16(0.53));

    for (int i = 0; i < 1000; i++)
        (void)alt_hold_update(&ah, F16(1.0), dt1);
    CHECK(ah.i_term == i_after);
    CHECK(alt_hold_output_throttle(&ah) == out_after);

    /* Negative saturation clamps to min_thr with the same freeze. */
    alt_hold_disengage(&ah);
    cfg.vel_i = 0;              /* reset I and start fresh with base 0.2 */
    alt_hold_set_config(&ah, &cfg);
    CHECK(alt_hold_engage(&ah, F16(0.2)));
    cfg.vel_i = F16(0.001);
    alt_hold_set_config(&ah, &cfg);

    for (int i = 0; i < 200; i++)
        (void)alt_hold_update(&ah, F16(0.0), dt1);

    fix16_t i_low = ah.i_term;
    fix16_t out_low = alt_hold_output_throttle(&ah);
    CHECK(i_low < 0);
    CHECK(i_low > -F16(0.08));
    CHECK(out_low >= cfg.min_thr);
    CHECK(out_low <= F16(0.17));

    for (int i = 0; i < 1000; i++)
        (void)alt_hold_update(&ah, F16(0.0), dt1);
    CHECK(ah.i_term == i_low);
    CHECK(alt_hold_output_throttle(&ah) == out_low);
}

static void test_small_integral_step(void)
{
    /* At 500 Hz with the tuned ALT_VEL_I (0.0002), multiplying vel_i * error
     * * dt in two fix16_mul() calls rounds the whole step to zero for a
     * 20 cm/s error (the old underflow).  The exact Q16 triple product must
     * still accumulate a non-zero integral. */
    alt_hold_config_t cfg = default_cfg();
    cfg.vel_p = 0;
    alt_hold_t ah;
    alt_hold_init(&ah, &cfg);

    fix16_t dt = F16(0.002);
    alt_hold_estimator_update(&ah, 5000, dt);
    alt_hold_estimator_update(&ah, 5000, dt);
    CHECK(alt_hold_engage(&ah, F16(0.5)));

    ah.vs_cm_s = F16(20.0);             /* vs_target is 0 -> -20 cm/s error */
    for (int i = 0; i < 500; i++)
        (void)alt_hold_update(&ah, F16(0.5), dt);

    CHECK(ah.i_term <= -450);
    CHECK(ah.i_term >= -550);
    CHECK(alt_hold_output_throttle(&ah) < F16(0.5));
}

static void test_config_update(void)
{
    alt_hold_config_t cfg = default_cfg();
    alt_hold_t ah;
    alt_hold_init(&ah, &cfg);

    alt_hold_config_t cfg2 = cfg;
    cfg2.pos_p = F16(1.0);
    cfg2.max_thr = F16(0.7);
    alt_hold_set_config(&ah, &cfg2);
    CHECK(ah.cfg.pos_p == F16(1.0));
    CHECK(ah.cfg.max_thr == F16(0.7));
}

int main(void)
{
    RUN(test_estimator_init_and_reset);
    RUN(test_estimator_tracks_climb);
    RUN(test_estimator_rejects_jump);
    RUN(test_negative_altitude_rounding);
    RUN(test_engage_and_neutral_hold);
    RUN(test_target_integrates_from_stick);
    RUN(test_target_range_clamp);
    RUN(test_output_clamps);
    RUN(test_integral_anti_windup);
    RUN(test_small_integral_step);
    RUN(test_config_update);
    TEST_MAIN_END();
}
