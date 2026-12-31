/***********************************************************************************
 * FILE ID         : test_flight_battery.c
 * PROJECT         : LATTICE - ARIES V3
 * DESCRIPTION     : Host test: the battery state in the real flight loop.  It warns
 *                   and it refuses arming on CRITICAL, but it never changes a
 *                   flight.  Also the rules of BATT_DIVIDER and BATT_ACTION.
 ***********************************************************************************/
#include "still_drone.h"
#include "fake_adc.h"
#include "params.h"

#define FULL    16000
#define LOW     13600
#define EMPTY   12000

static void start(int32_t pack_mv)
{
    g_fake_pack_mv = pack_mv;
    (void)orchestrator_init();
    params_init();
    run(4000);                                  /* gyro calibration */
    CHECK(orchestrator_state() == ORCH_STATE_DISARMED);
}

static battery_state_t state(void)
{
    orchestrator_status_t st;
    orchestrator_get_status(&st);
    return st.battery.state;
}

/* 0 = armed, else the reason */
static int arm(void)
{
    event_t e;
    uint16_t mark = events_latest();
    orchestrator_request_arm(false);
    orchestrator_set_throttle(0);
    orchestrator_request_arm(true);
    run(10);
    if (orchestrator_is_armed())
        return 0;
    return find_events(mark, EV_ARM_REFUSED, &e) ? e.aux : -1;
}

static void disarm(void)
{
    orchestrator_request_arm(false);
    run(10);
    CHECK(!orchestrator_is_armed());
}

static void test_unknown_warns_and_arms(void)
{
    event_t e;
    uint16_t mark = events_latest();
    g_fake_pack_mv = -1;
    (void)orchestrator_init();
    run(2900);
    CHECK_EQ(find_events(mark, EV_BATTERY, &e), 0);     /* quiet for 3 s */
    run(2000);
    CHECK_EQ(find_events(mark, EV_BATTERY, &e), 1);
    CHECK(e.aux == BATTERY_UNKNOWN && e.severity == EV_WARNING && e.value == 0);
    for (int i = 0; i < 2; i++)
    {
        mark = events_latest();
        CHECK_EQ(arm(), 0);
        CHECK_EQ(find_events(mark, EV_BATTERY, &e), 1);         /* at each arming */
        run(5000);
        CHECK_EQ(find_events(mark, EV_BATTERY, &e), 1);
        disarm();
    }
}

static void test_low_warns_once(void)
{
    event_t e;
    start(FULL);
    CHECK_EQ(state(), BATTERY_OK);
    CHECK_EQ(arm(), 0);
    disarm();
    uint16_t mark = events_latest();
    g_fake_pack_mv = LOW;
    run(20000);
    CHECK_EQ(state(), BATTERY_LOW);
    CHECK_EQ(find_events(mark, EV_BATTERY, &e), 1);
    CHECK(e.aux == BATTERY_LOW && e.severity == EV_WARNING);
    CHECK(e.value > 13500 && e.value < 14000);
    CHECK_EQ(arm(), 0);
    disarm();
}

static void test_critical_refuses_arming(void)
{
    event_t e;
    start(EMPTY);
    run(5000);
    CHECK_EQ(state(), BATTERY_CRITICAL);
    CHECK_EQ(arm(), EV_ARM_BATTERY);
    uint16_t mark = events_latest();
    run(30000);
    int n = find_events(mark, EV_BATTERY, &e);
    CHECK(n == 3);                                      /* every 10 s */
    CHECK(e.aux == BATTERY_CRITICAL && e.severity == EV_CRITICAL);
    g_fake_pack_mv = FULL;                              /* it recovers: still refused */
    run(10000);
    CHECK_EQ(arm(), EV_ARM_BATTERY);
}

/* The same flight with a full pack and with one that goes empty in the air. */
static void fly(int32_t pack_mv, bool action, uint16_t (*out)[4], uint32_t n)
{
    start(FULL);
    orchestrator_set_batt_action(action, false);
    CHECK_EQ(orchestrator_get_batt_action(), action);
    CHECK_EQ(arm(), 0);
    g_fake_pack_mv = pack_mv;
    for (uint32_t i = 0; i < n; i++)
    {
        orchestrator_set_throttle(i < 100 ? F16(0.02) : F16(0.55));
        orchestrator_set_attitude_setpoint(i > 2000 ? F16(3.0) : 0, 0, 0);
        run(2);
        orchestrator_status_t st;
        orchestrator_get_status(&st);
        CHECK(st.state == ORCH_STATE_ARMED);
        memcpy(out[i], st.applied_us, sizeof(out[i]));
    }
}

static void test_flight_is_not_touched(void)
{
    static uint16_t a[5000][4], b[5000][4];
    fly(FULL, false, a, 5000);
    CHECK_EQ(state(), BATTERY_OK);
    fly(EMPTY, false, b, 5000);
    CHECK_EQ(state(), BATTERY_CRITICAL);
    CHECK_EQ(memcmp(a, b, sizeof(a)), 0);
}

static int32_t get(const char *name)
{
    param_info_t p;
    CHECK(params_get((uint16_t)params_find(name), &p));
    return p.value;
}

static void set(const char *name, int32_t v) { (void)params_set((uint16_t)params_find(name), v, NULL); }

static void test_parameters(void)
{
    start(-1);
    CHECK_EQ(get("BATT_DIVIDER"), 6600);
    CHECK_EQ(get("BATT_ACTION"), 0);                    /* off by default */
    set("BATT_ACTION", 1);
    CHECK_EQ(get("BATT_ACTION"), 0);                    /* no voltage: refused */

    start(FULL);
    CHECK_EQ(get("BATT_ACTION"), 0);
    set("BATT_ACTION", 1);
    CHECK_EQ(get("BATT_ACTION"), 1);
    set("BATT_DIVIDER", 6600);                          /* no change */
    CHECK_EQ(get("BATT_ACTION"), 1);
    set("BATT_DIVIDER", 6700);
    CHECK_EQ(get("BATT_DIVIDER"), 6700);
    CHECK_EQ(get("BATT_ACTION"), 0);                    /* check the voltage first */

    /* saved values, in either order, before any voltage has been read */
    for (int order = 0; order < 2; order++)
    {
        start(-1);
        params_loading(true);
        set(order ? "BATT_ACTION" : "BATT_DIVIDER", order ? 1 : 6700);
        set(order ? "BATT_DIVIDER" : "BATT_ACTION", order ? 6700 : 1);
        params_loading(false);
        CHECK(get("BATT_DIVIDER") == 6700 && get("BATT_ACTION") == 1);
    }

    start(FULL);
    CHECK_EQ(arm(), 0);
    set("BATT_ACTION", 1);
    set("BATT_DIVIDER", 7000);
    CHECK(get("BATT_DIVIDER") == 6600 && get("BATT_ACTION") == 0);      /* not while armed */
}

int main(void)
{
    still_drone_reset();
    RUN(test_unknown_warns_and_arms);
    RUN(test_low_warns_once);
    RUN(test_critical_refuses_arming);
    RUN(test_flight_is_not_touched);
    RUN(test_parameters);
    TEST_MAIN_END();
}
