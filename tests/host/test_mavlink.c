/***********************************************************************************
 * FILE ID         : test_mavlink.c
 * PROJECT         : LATTICE - ARIES V3
 * DESCRIPTION     : Host test of the MAVLink telemetry (mavlink_out.c through
 *                   tune_link.c): when messages are sent, how often, and that
 *                   they never take room from log or tuning data.
 *
 * What is INSIDE the packets is checked with pymavlink, an independent decoder:
 * with a file name as argument this program also writes every captured packet
 * there as "<case> <hex>", and test_mavlink_decode.py decodes them.
 ***********************************************************************************/
#include "tune_link_helpers.h"
#include "fake_orchestrator.h"
#include "mavlink_out.h"
#include "params.h"
#include "events.h"
#include "gps.h"
#include "hal_timer.h"

#include <math.h>
#include <stdlib.h>

#define ID_HEARTBEAT    0U
#define ID_SYS_STATUS   1U
#define ID_ATTITUDE     30U
#define ID_POSITION     33U
#define ID_STATUSTEXT   253U

static frame_t F[4000];
static FILE *g_out;

static uint32_t mav_id(const frame_t *f)
{
    return (uint32_t)f->p[7] | ((uint32_t)f->p[8] << 8) | ((uint32_t)f->p[9] << 16);
}

static int count_type(int n, uint8_t type)
{
    int c = 0;
    for (int i = 0; i < n; i++)
        c += F[i].type == type;
    return c;
}

static int count_mav(int n, uint32_t id)
{
    int c = 0;
    for (int i = 0; i < n; i++)
        c += F[i].type == T_MAVLINK && mav_id(&F[i]) == id;
    return c;
}

static void ask(void) { h_send(UART_ESP, C_MAVLINK, NULL, 0); }

/* 2 ms passes with the ESP32 asking every second, like the real loop. */
static void run_ms(uint32_t ms, bool mavlink)
{
    for (uint32_t t = 0; t < ms; t += 2U)
    {
        if (t % 1000U == 0U)
        {
            h_send(UART_ESP, C_PING, NULL, 0);
            if (mavlink)
                ask();
        }
        g_fake_orch.tick_count++;
        fake_time_advance_ms(2);
        tune_link_service();
    }
}

/* Take what was sent on UART2; write the MAVLink packets to the file. */
static int take(const char *name)
{
    int junk = 0;
    int n = h_frames(UART_ESP, F, 4000, &junk);
    CHECK_EQ(junk, 0);
    for (int i = 0; i < n && g_out != NULL; i++)
    {
        if (F[i].type != T_MAVLINK)
            continue;
        fprintf(g_out, "%s ", name);
        for (int k = 0; k < F[i].len; k++)
            fprintf(g_out, "%02x", F[i].p[k]);
        fprintf(g_out, "\n");
    }
    return n;
}

static void publish_gps(gps_fix_t fix, bool ok, int32_t alt_mm)
{
    gps_data_t d;
    memset(&d, 0, sizeof(d));
    d.fix = fix;
    d.fix_ok = ok;
    d.num_sv = 12;
    d.lat_e7 = 85241234;
    d.lon_e7 = -769366123;
    d.alt_msl_mm = alt_mm;
    d.vel_n_mms = 1500;
    d.vel_e_mms = -2500;
    d.vel_d_mms = 400000;                   /* 40000 cm/s: does not fit int16 */
    d.timestamp_ms = (uint32_t)hal_time_ms();
    gps_publish(&d);
}

/* ---- the integer fixed-point -> float conversion ---- */

static uint32_t bits_of(float f) { uint32_t u; memcpy(&u, &f, 4); return u; }

static void test_float_bits(void)
{
    CHECK_EQ(mavlink_out_float_bits(0, 0), bits_of(0.0f));
    CHECK_EQ(mavlink_out_float_bits(1, 0), bits_of(1.0f));
    CHECK_EQ(mavlink_out_float_bits(-3, -1), bits_of(-1.5f));
    CHECK_EQ(mavlink_out_float_bits(0x1FFFFFF, 0), bits_of(33554432.0f));   /* carry */
    CHECK_EQ(mavlink_out_float_bits(0x1000001, 0), bits_of(16777216.0f));   /* tie to even */
    CHECK_EQ(mavlink_out_float_bits(INT64_MIN, 0), bits_of(-9223372036854775808.0f));
    CHECK_EQ(mavlink_out_float_bits(1, -200), 0);
    CHECK_EQ(mavlink_out_float_bits(1, 200), bits_of(INFINITY));

    /* The laptop's own conversion is the reference: same bits, 200000 times. */
    srand(1);
    int wrong = 0;
    for (int i = 0; i < 200000; i++)
    {
        int64_t m = ((int64_t)rand() << 31) ^ rand();
        m >>= rand() % 62;
        if (rand() & 1) m = -m;
        int e = -(rand() % 60);
        long double exact = ldexpl((long double)m, e);
        wrong += mavlink_out_float_bits(m, e) != bits_of((float)exact);
    }
    CHECK_EQ(wrong, 0);
}

/* ---- when it is sent ---- */

static void test_silent_until_asked(void)
{
    run_ms(2000, false);
    CHECK_EQ(count_type(take("-"), T_MAVLINK), 0);
}

static void test_starting(void)
{
    run_ms(2000, true);
    int n = take("starting");
    CHECK_EQ(count_mav(n, ID_HEARTBEAT), 2);
    CHECK_EQ(count_mav(n, ID_SYS_STATUS), 0);
    CHECK_EQ(count_mav(n, ID_ATTITUDE), 0);
    CHECK(h_find_ack(F, n, C_MAVLINK) == NULL);     /* no reply once a second */
}

static void test_rates_disarmed(void)
{
    tune_link_set_running();
    run_ms(2000, true);                     /* past the start-up events */
    take("-");
    run_ms(10000, true);
    int n = take("disarmed");
    CHECK_EQ(count_mav(n, ID_HEARTBEAT), 10);
    CHECK_EQ(count_mav(n, ID_SYS_STATUS), 10);
    CHECK(count_mav(n, ID_ATTITUDE) >= 95 && count_mav(n, ID_ATTITUDE) <= 100);
    CHECK_EQ(count_mav(n, ID_POSITION), 0);         /* no GPS */
    CHECK_EQ(count_mav(n, ID_STATUSTEXT), 0);       /* no events */
}

static void test_one_message_per_pass(void)
{
    run_ms(4000, false);                    /* off ... */
    take("-");
    ask();                                  /* ... on: everything is due at once */
    for (int i = 0; i < 20; i++)
    {
        fake_time_advance_ms(2);
        tune_link_service();
        CHECK(count_type(take("-"), T_MAVLINK) <= 1);
    }
}

static void test_attitude(void)
{
    g_fake_orch.state = ORCH_STATE_ARMED;
    g_fake_orch.roll_deg = F16(12.5);
    g_fake_orch.pitch_deg = F16(-30.25);
    g_fake_orch.gyro[0] = F16(100.0);
    g_fake_orch.gyro[1] = F16(-0.5);
    g_fake_orch.gyro[2] = F16(360.0);
    g_fake_orch.compass_ok = g_fake_orch.compass_valid = true;
    g_fake_orch.heading_cdeg = 27000;       /* west = -90 deg */
    run_ms(2000, true);
    CHECK(count_mav(take("armed"), ID_ATTITUDE) > 0);

    g_fake_orch.compass_ok = false;
    run_ms(2000, true);
    take("nocompass");

    g_fake_orch.imu_bad = true;             /* no estimate: no ATTITUDE */
    g_fake_orch.state = ORCH_STATE_FAILSAFE;
    run_ms(2000, true);
    CHECK_EQ(count_mav(take("failsafe"), ID_ATTITUDE), 0);
    g_fake_orch.imu_bad = false;
    g_fake_orch.state = ORCH_STATE_DISARMED;
}

static void test_position_needs_a_good_fix(void)
{
    const struct { gps_fix_t fix; bool ok; } bad[] =
        { { GPS_FIX_NONE, true }, { GPS_FIX_2D, true }, { GPS_FIX_3D, false },
          { GPS_FIX_DEAD_RECKONING, true }, { GPS_FIX_TIME_ONLY, true } };
    for (unsigned i = 0; i < sizeof(bad) / sizeof(bad[0]); i++)
    {
        publish_gps(bad[i].fix, bad[i].ok, 50000);
        run_ms(900, true);
        CHECK_EQ(count_mav(take("-"), ID_POSITION), 0);
    }

    publish_gps(GPS_FIX_3D, true, 50000);   /* disarmed at 50 m */
    run_ms(900, true);
    CHECK(count_mav(take("gps_ground"), ID_POSITION) >= 1);

    g_fake_orch.state = ORCH_STATE_ARMED;
    g_fake_orch.compass_ok = true;
    publish_gps(GPS_FIX_3D, true, 62500);   /* 12.5 m higher */
    run_ms(900, true);
    CHECK(count_mav(take("gps_air"), ID_POSITION) >= 1);
    g_fake_orch.state = ORCH_STATE_DISARMED;

    run_ms(1000, true);                     /* no new solution: old after 1 s */
    take("-");
    run_ms(2000, true);
    CHECK_EQ(count_mav(take("-"), ID_POSITION), 0);
}

static void test_events_as_text(void)
{
    events_post(EV_CRITICAL, EV_RC_LOST, 1, 0);
    events_post(EV_WARNING, EV_LOOP_OVERRUN, 65535, -2147483647 - 1);   /* longest */
    events_post(EV_INFO, EV_SELFTEST_ITEM, 4, 3);
    events_post(EV_NOTICE, (ev_code_t)99, 7, -5);                       /* unknown */
    run_ms(2000, true);
    CHECK_EQ(count_mav(take("events"), ID_STATUSTEXT), 4);

    /* A burst is spread out, and only the newest 32 events exist. */
    for (int i = 0; i < 100; i++)
        events_post(EV_INFO, EV_TAKEOFF, 0, i);
    run_ms(1000, true);
    int first = count_mav(take("-"), ID_STATUSTEXT);
    CHECK(first >= 4 && first <= 5);
    run_ms(10000, true);
    CHECK_EQ(first + count_mav(take("-"), ID_STATUSTEXT), (int)EVENTS_RING_SIZE);
}

/* Every known code gives real words, not the "Event <n>" fallback. */
static void test_all_codes_have_text(void)
{
    for (int code = EV_BOOT; code <= EV_SELFTEST_ITEM; code++)
        events_post(EV_INFO, (ev_code_t)code, 1, 1);
    run_ms(8000, true);
    CHECK_EQ(count_mav(take("allcodes"), ID_STATUSTEXT), EV_SELFTEST_ITEM);
}

static void test_stops_when_not_asked(void)
{
    run_ms(4000, false);
    take("-");
    run_ms(2000, false);
    CHECK_EQ(count_type(take("-"), T_MAVLINK), 0);
}

/* The clock moves while a pass runs: a request stamped later than the pass
 * must not look like a time-out. */
static void test_clock_moves_inside_a_pass(void)
{
    fake_time_auto_us(700);
    ask();
    int seen = 0;
    for (int i = 0; i < 2000; i++)
        tune_link_service();
    seen = count_type(take("-"), T_MAVLINK);
    fake_time_auto_us(0);
    CHECK(seen >= 5);
}

static void test_usb_gets_none(void)
{
    fake_uart_tx_clear(UART_USB);
    h_send(UART_USB, C_MAVLINK, NULL, 0);
    run_ms(2000, true);
    take("-");
    int n = h_frames(UART_USB, F, 4000, NULL);
    CHECK(n > 0);
    CHECK_EQ(count_type(n, T_MAVLINK), 0);
}

/* ---- priority on UART2 ---- */

typedef struct { int sample, event, param, hb, mav, dropped; } load_t;

/* 4 s of heavy traffic: fast samples plus a full parameter list and a replay
 * of all events, twice (what the ESP32 asks for when it opens a log). */
static load_t heavy(bool mavlink, uint8_t hz, uint32_t bytes_per_ms)
{
    load_t l;
    memset(&l, 0, sizeof(l));
    run_ms(4000, false);
    take("-");
    fake_uart_set_queue(UART_ESP, 1024, bytes_per_ms);      /* UART_TX_RING */

    uint8_t stream[2] = { hz, 0 }, from[2] = { 1, 0 };
    h_send(UART_ESP, C_STREAM, stream, 2);
    uint16_t before = 0, after = 0;
    bool first = true;
    for (int half = 0; half < 2; half++)
    {
        h_send(UART_ESP, C_EVENTS, from, 2);
        h_send(UART_ESP, C_LIST, NULL, 0);
        run_ms(2000, mavlink);
        int n = take("-");
        l.sample += count_type(n, T_SAMPLE);
        l.event  += count_type(n, T_EVENT);
        l.param  += count_type(n, T_PARAM);
        l.hb     += count_type(n, T_HEARTBEAT);
        l.mav    += count_type(n, T_MAVLINK);
        for (int i = 0; i < n; i++)
            if (F[i].type == T_HEARTBEAT)
            {
                after = h_u16(F[i].p + 16);                 /* tx_dropped */
                if (first) { before = after; first = false; }
            }
    }
    l.dropped = (uint16_t)(after - before);
    stream[0] = 0;
    fake_uart_set_queue(UART_ESP, 0, 0);
    h_send(UART_ESP, C_STREAM, stream, 2);
    run_ms(100, false);
    take("-");
    return l;
}

static void test_never_takes_room_from_tuning(void)
{
    /* 250000 baud = 25 bytes per ms; the fastest stream allowed */
    load_t without = heavy(false, 250, 25);
    load_t with = heavy(true, 250, 25);
    printf("       250 Hz: samples %d/%d events %d/%d params %d/%d dropped %d/%d mavlink %d/%d (off/on)\n",
           without.sample, with.sample, without.event, with.event,
           without.param, with.param, without.dropped, with.dropped, without.mav, with.mav);
    CHECK_EQ(without.mav, 0);
    CHECK(with.mav > 0);
    CHECK_EQ(with.sample, without.sample);
    CHECK_EQ(with.event, without.event);
    CHECK_EQ(with.param, without.param);
    CHECK_EQ(with.hb, without.hb);
    CHECK_EQ(without.dropped, 0);
    CHECK_EQ(with.dropped, 0);
}

static void test_overloaded_link_drops_mavlink_first(void)
{
    /* Half the real speed: the samples alone (16 bytes/ms) fill the link. */
    load_t with = heavy(true, 250, 12);
    printf("       overload: samples %d, dropped %d, mavlink %d\n",
           with.sample, with.dropped, with.mav);
    CHECK(with.dropped > 0);                /* it really is overloaded */
    CHECK(with.mav <= 1);
}

/* The rule itself: nothing is queued behind more than 16 waiting bytes. */
static void test_waits_for_an_empty_queue(void)
{
    static const uint8_t filler[17];
    run_ms(4000, false);
    take("-");
    fake_uart_set_queue(UART_ESP, 1024, 0);             /* nothing leaves */
    CHECK(hal_uart_write_nb(UART_ESP, filler, 17) == 17);
    fake_uart_tx_clear(UART_ESP);
    ask();
    for (int i = 0; i < 50; i++)
    {
        fake_time_advance_ms(2);
        tune_link_service();
    }
    CHECK_EQ(count_type(take("-"), T_MAVLINK), 0);
    fake_uart_set_queue(UART_ESP, 0, 0);                /* free again */
    tune_link_service();
    CHECK_EQ(count_type(take("-"), T_MAVLINK), 1);
}

static void test_not_safe(void)
{
    tune_link_set_not_safe(TL_FAIL_IMU | TL_FAIL_RC);
    run_ms(4000, false);
    take("-");
    run_ms(2000, true);
    int n = take("notsafe");
    CHECK_EQ(count_mav(n, ID_HEARTBEAT), 2);
    CHECK_EQ(count_mav(n, ID_SYS_STATUS), 2);
    CHECK_EQ(count_mav(n, ID_ATTITUDE), 0);
}

int main(int argc, char **argv)
{
    if (argc > 1)
    {
        g_out = fopen(argv[1], "w");
        if (g_out == NULL) { perror(argv[1]); return 2; }
    }
    fake_uart_reset();
    fake_flash_reset();
    fake_time_set_us(1000000);
    fake_orch_reset();
    params_init();
    tune_link_begin_startup();

    RUN(test_float_bits);
    RUN(test_silent_until_asked);
    RUN(test_starting);
    RUN(test_rates_disarmed);
    RUN(test_one_message_per_pass);
    RUN(test_attitude);
    RUN(test_position_needs_a_good_fix);
    RUN(test_events_as_text);
    RUN(test_all_codes_have_text);
    RUN(test_stops_when_not_asked);
    RUN(test_clock_moves_inside_a_pass);
    RUN(test_usb_gets_none);
    RUN(test_never_takes_room_from_tuning);
    RUN(test_overloaded_link_drops_mavlink_first);
    RUN(test_waits_for_an_empty_queue);
    RUN(test_not_safe);
    if (g_out != NULL)
        fclose(g_out);
    TEST_MAIN_END();
}
