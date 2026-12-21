/***********************************************************************************
 * FILE ID         : test_params.c
 * PROJECT         : LATTICE - ARIES V3
 * DESCRIPTION     : Host test of app/src/params.c (tunable parameter table)
 ***********************************************************************************/
#include "test.h"
#include "fake_hal.h"
#include "fake_orchestrator.h"
#include "params.h"

static int32_t id_of(const char *name)
{
    int32_t id = params_find(name);
    CHECK(id >= 0);
    return id;
}

static int32_t value_of(const char *name)
{
    param_info_t pi;
    CHECK(params_get((uint16_t)id_of(name), &pi));
    return pi.value;
}

static void setup(void)
{
    fake_orch_reset();
    params_init();
}

static void test_table(void)
{
    setup();
    CHECK_EQ(params_count(), 30);
    param_info_t pi;
    CHECK(!params_get(params_count(), &pi));
    CHECK(!params_get(0, NULL));
    for (uint16_t i = 0; i < params_count(); i++)
    {
        CHECK(params_get(i, &pi));
        CHECK_EQ(pi.id, i);
        CHECK(strlen(pi.name) <= PARAM_NAME_LEN);     /* fits a flash record */
        CHECK(pi.min <= pi.def && pi.def <= pi.max);  /* defaults in range */
        CHECK_EQ(params_find(pi.name), i);            /* names unique */
    }
    CHECK_EQ(params_find("NO_SUCH_PARAM"), -1);
    CHECK_EQ(params_find("RATE_ROLL"), -1);           /* prefix is not a match */
}

static void test_scaling_roundtrip(void)
{
    setup();
    /* defaults read back as the decimal values written in orchestrator.c */
    CHECK_EQ(value_of("RATE_ROLL_P"), 12000);     /* 0.0012, 7 decimals */
    CHECK_EQ(value_of("RATE_ROLL_D"), 300);       /* 0.00003 */
    CHECK_EQ(value_of("RATE_ROLL_DLPF"), 200);    /* 20.0 Hz */
    CHECK_EQ(value_of("ITERM_TAKEOFF"), 25);      /* 0.25 */
    CHECK_EQ(value_of("ANGLE_P"), 300);           /* 3.00 */

    int32_t applied = 0;
    CHECK_EQ(params_set((uint16_t)id_of("RATE_PITCH_D"), 210, &applied), PARAM_OK);
    CHECK_EQ(applied, 210);
    CHECK_EQ(params_set((uint16_t)id_of("RATE_PITCH_DLPF"), 150, &applied), PARAM_OK);
    CHECK_EQ(applied, 150);
    CHECK_EQ(g_fake_orch.pid[ORCH_AXIS_PITCH].dterm_cutoff_hz, F16(15.0));
    CHECK_EQ(params_set((uint16_t)id_of("ITERM_TAKEOFF"), 40, &applied), PARAM_OK);
    CHECK_EQ(applied, 40);
    /* negative trims round symmetrically */
    CHECK_EQ(params_set((uint16_t)id_of("ACC_TRIM_PITCH"), -40, &applied), PARAM_OK);
    CHECK_EQ(applied, -40);
    CHECK_EQ(value_of("ACC_TRIM_PITCH"), -40);
    /* other axes untouched */
    CHECK_EQ(value_of("RATE_ROLL_D"), 300);
}

static void test_alt_hold_scaling_and_rules(void)
{
    setup();
    /* Defaults after SITL tuning, read back at their wire precision. */
    CHECK_EQ(value_of("ALT_POS_P"), 30);          /* 0.30, 2 decimals */
    CHECK_EQ(value_of("ALT_VEL_P"), 9);           /* 0.0009, 4 decimals */
    CHECK_EQ(value_of("ALT_VEL_I"), 20);          /* 0.0002, 5 decimals */
    CHECK_EQ(value_of("ALT_MAX_VS"), 100);        /* cm/s */
    CHECK_EQ(value_of("ALT_MIN_THR"), 15);        /* 0.15 */
    CHECK_EQ(value_of("ALT_MAX_THR"), 85);        /* 0.85 */

    int32_t applied = 0;
    CHECK_EQ(params_set((uint16_t)id_of("ALT_POS_P"), 45, &applied), PARAM_OK);
    CHECK_EQ(applied, 45);
    CHECK_EQ(value_of("ALT_POS_P"), 45);
    CHECK_EQ(g_fake_orch.alt_cfg.pos_p, (45 * 65536 + 50) / 100);

    CHECK_EQ(params_set((uint16_t)id_of("ALT_VEL_P"), 12, &applied), PARAM_OK);
    CHECK_EQ(value_of("ALT_VEL_P"), 12);
    CHECK_EQ(g_fake_orch.alt_cfg.vel_p, (12 * 65536 + 5000) / 10000);

    CHECK_EQ(params_set((uint16_t)id_of("ALT_VEL_I"), 50, &applied), PARAM_OK);
    CHECK_EQ(value_of("ALT_VEL_I"), 50);
    CHECK_EQ(g_fake_orch.alt_cfg.vel_i, (50 * 65536 + 50000) / 100000);

    CHECK_EQ(params_set((uint16_t)id_of("ALT_MAX_VS"), 150, &applied), PARAM_OK);
    CHECK_EQ(g_fake_orch.alt_cfg.max_vs, F16(150.0));

    CHECK_EQ(params_set((uint16_t)id_of("ALT_MIN_THR"), 20, &applied), PARAM_OK);
    CHECK_EQ(g_fake_orch.alt_cfg.min_thr, (20 * 65536 + 50) / 100);
    CHECK_EQ(params_set((uint16_t)id_of("ALT_MAX_THR"), 75, &applied), PARAM_OK);
    CHECK_EQ(g_fake_orch.alt_cfg.max_thr, (75 * 65536 + 50) / 100);

    /* Range clamps: 10 cm/s minimum climb rate, 1.00 maximum throttle. */
    CHECK_EQ(params_set((uint16_t)id_of("ALT_MAX_VS"), 0, &applied), PARAM_OK);
    CHECK_EQ(applied, 10);
    CHECK_EQ(params_set((uint16_t)id_of("ALT_MAX_THR"), 999, &applied), PARAM_OK);
    CHECK_EQ(applied, 100);
    CHECK_EQ(g_fake_orch.alt_cfg.max_thr, FIX16_ONE);

    /* All six gains are disarmed-only. */
    fix16_t pos_before = g_fake_orch.alt_cfg.pos_p;
    g_fake_orch.state = ORCH_STATE_ARMED;
    CHECK_EQ(params_set((uint16_t)id_of("ALT_POS_P"), 40, &applied), PARAM_ERR_ARMED);
    CHECK_EQ(g_fake_orch.alt_cfg.pos_p, pos_before);
    g_fake_orch.state = ORCH_STATE_DISARMED;

    CHECK_EQ(params_reset_defaults(), PARAM_OK);
    CHECK_EQ(value_of("ALT_POS_P"), 30);
    CHECK_EQ(value_of("ALT_VEL_P"), 9);
    CHECK_EQ(value_of("ALT_VEL_I"), 20);
    CHECK_EQ(value_of("ALT_MAX_VS"), 100);
    CHECK_EQ(value_of("ALT_MIN_THR"), 15);
    CHECK_EQ(value_of("ALT_MAX_THR"), 85);
}

static void test_clamp_and_bad_id(void)
{
    setup();
    int32_t applied = 0;
    CHECK_EQ(params_set((uint16_t)id_of("RATE_ROLL_P"), 99999999, &applied), PARAM_OK);
    CHECK_EQ(applied, 200000);                    /* clamped to 0.02 */
    CHECK_EQ(params_set((uint16_t)id_of("GYRO_LPF_HZ"), 1, &applied), PARAM_OK);
    CHECK_EQ(applied, 100);                       /* clamped to 10 Hz */
    CHECK_EQ(params_set(params_count(), 1, &applied), PARAM_ERR_ID);
}

static void test_armed_rules(void)
{
    setup();
    g_fake_orch.state = ORCH_STATE_ARMED;
    int32_t applied = 0;
    /* not flagged "armed ok": refused, value unchanged */
    CHECK_EQ(params_set((uint16_t)id_of("RATE_ROLL_DLPF"), 150, &applied), PARAM_ERR_ARMED);
    CHECK_EQ(applied, 200);
    /* armed ok: lowering is fine */
    CHECK_EQ(params_set((uint16_t)id_of("RATE_ROLL_P"), 6000, &applied), PARAM_OK);
    CHECK_EQ(applied, 6000);
    /* raising more than 2x in one step is refused */
    CHECK_EQ(params_set((uint16_t)id_of("RATE_ROLL_P"), 12001, &applied), PARAM_ERR_STEP);
    CHECK_EQ(applied, 6000);
    CHECK_EQ(params_set((uint16_t)id_of("RATE_ROLL_P"), 12000, &applied), PARAM_OK);
    /* from 0 it may not be raised at all while armed */
    CHECK_EQ(params_set((uint16_t)id_of("RATE_YAW_D"), 10, &applied), PARAM_ERR_STEP);
    CHECK_EQ(params_reset_defaults(), PARAM_ERR_ARMED);
}

static void test_reset_defaults(void)
{
    setup();
    int32_t applied;
    params_set((uint16_t)id_of("RATE_ROLL_D"), 210, &applied);
    params_set((uint16_t)id_of("ITERM_TAKEOFF"), 40, &applied);
    CHECK_EQ(params_reset_defaults(), PARAM_OK);
    CHECK_EQ(value_of("RATE_ROLL_D"), 300);
    CHECK_EQ(value_of("ITERM_TAKEOFF"), 25);
}

int main(void)
{
    RUN(test_table);
    RUN(test_scaling_roundtrip);
    RUN(test_alt_hold_scaling_and_rules);
    RUN(test_clamp_and_bad_id);
    RUN(test_armed_rules);
    RUN(test_reset_defaults);
    TEST_MAIN_END();
}
