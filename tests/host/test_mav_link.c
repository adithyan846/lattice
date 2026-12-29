/***********************************************************************************
 * FILE ID         : test_mav_link.c
 * PROJECT         : LATTICE - ARIES V3
 * DESCRIPTION     : Host test of the two-way radio link (mav_link.c, mission.c,
 *                   mavlink_out.c) on fake hardware.
 *
 * Without arguments: timing rules that need no ground station.
 * With --serve: the board on a pipe.  test_mav_link_gcs.py plays the ground
 * station with pymavlink over a bad radio; time only moves when it says so.
 * One command per line, one answer per line:
 *     t <ms> <hex or ->      bytes arrive, <ms> pass   -> "<revision> <hex or ->"
 *     mission                -> "<count> <current> lat,lon,alt,hold,radius ..."
 *     calls                  -> commands the handler got, e.g. "0 1"
 *     arm|alt|fsd|nav|handler|reached <n>, batt <mv> <ca> <pct>, gps <fix, -1 off>
 ***********************************************************************************/
#include "test.h"
#include "fake_hal.h"
#include "fake_orchestrator.h"
#include "board.h"
#include "gps.h"
#include "mav_link.h"
#include "mission.h"
#include "tune_link.h"

#include <stdlib.h>

/* ---- fake GPS ---- */
static int g_gps_fix = -1;
bool gps_enabled(void)              { return g_gps_fix >= 0; }
bool gps_alive(uint32_t now_ms)     { (void)now_ms; return g_gps_fix > 0; }
bool gps_get_latest(gps_data_t *d)
{
    memset(d, 0, sizeof(*d));
    d->fix = (gps_fix_t)g_gps_fix;
    d->fix_ok = g_gps_fix >= 2;
    d->num_sv = 11;
    d->lat_e7 = 85241234;
    d->lon_e7 = 769366123;
    d->alt_msl_mm = 51000;
    d->h_acc_mm = 1500;
    d->v_acc_mm = 2500;
    d->valid = true;
    return g_gps_fix > 0;
}

/* ---- fake navigation ---- */
static int g_handler_mode;              /* 1 = does it, 2 = refuses */
static char g_calls[4096];
static bool handler(mav_link_command_t c)
{
    static const mav_link_nav_t nav[] = { MAV_LINK_NAV_MISSION, MAV_LINK_NAV_RTL,
                                          MAV_LINK_NAV_LAND, MAV_LINK_NAV_HOLD };
    size_t n = strlen(g_calls);
    snprintf(g_calls + n, sizeof(g_calls) - n, "%d ", (int)c);
    if (g_handler_mode != 1)
        return false;
    mav_link_set_nav(nav[c]);
    return true;
}

static void run_ms(uint32_t ms)
{
    for (uint32_t t = 0; t < ms; t += 2U)
    {
        fake_time_advance_ms(2);
        g_fake_orch.tick_count++;
        tune_link_service();
        mav_link_service();
    }
}

static void boot(void)
{
    fake_time_set_us(5000000);
    fake_uart_reset();
    fake_orch_reset();
    /* 57600 baud = 5.76 bytes per ms; 5 is the pessimistic whole number */
    fake_uart_set_queue(BOARD_RADIO_UART, 1024, 5);
    tune_link_init();
    mav_link_init();
    tune_link_set_running();
}

/* ---- serve ---- */
static int serve(void)
{
    static char line[70000];
    static uint8_t raw[32768];
    boot();
    while (fgets(line, sizeof(line), stdin) != NULL)
    {
        int n = 0, a = 0, b = 0, c = 0;
        char word[16] = "";
        if (sscanf(line, "%15s %n", word, &n) != 1)
            continue;
        const char *rest = line + n;
        (void)sscanf(rest, "%d %d %d", &a, &b, &c);
        if (strcmp(word, "t") == 0)
        {
            const char *h = strchr(rest, ' ');
            uint32_t len = 0;
            unsigned v;
            while (h != NULL && sscanf(h + 1 + 2U * len, "%2x", &v) == 1)
                raw[len++] = (uint8_t)v;
            fake_uart_tx_clear(BOARD_RADIO_UART);
            fake_uart_push_rx(BOARD_RADIO_UART, raw, len);
            run_ms((uint32_t)a);
            printf("%u ", mission_revision());
            uint32_t out = fake_uart_tx_len(BOARD_RADIO_UART);
            for (uint32_t i = 0; i < out; i++)
                printf("%02x", fake_uart_tx(BOARD_RADIO_UART)[i]);
            printf(out ? "\n" : "-\n");
        }
        else if (strcmp(word, "mission") == 0)
        {
            mission_item_t m;
            printf("%d %d", mission_count(), mission_current());
            for (uint16_t i = 0; mission_get(i, &m); i++)
                printf(" %d,%d,%d,%d,%d", m.lat_e7, m.lon_e7, m.alt_cm, m.hold_s, m.accept_radius_cm);
            printf("\n");
        }
        else if (strcmp(word, "calls") == 0)
        {
            printf("%s\n", g_calls);
            g_calls[0] = '\0';
        }
        else
        {
            if (strcmp(word, "arm") == 0)
                g_fake_orch.state = a ? ORCH_STATE_ARMED : ORCH_STATE_DISARMED;
            else if (strcmp(word, "alt") == 0)
                g_fake_orch.alt_hold_active = a != 0;
            else if (strcmp(word, "fsd") == 0)
                g_fake_orch.fs_descent = a != 0;
            else if (strcmp(word, "nav") == 0)
                mav_link_set_nav((mav_link_nav_t)a);
            else if (strcmp(word, "handler") == 0)
            {
                g_handler_mode = a;
                mav_link_set_handler(a ? handler : NULL);
            }
            else if (strcmp(word, "reached") == 0)
                mav_link_mission_reached((uint16_t)a);
            else if (strcmp(word, "batt") == 0)
                mav_link_set_battery((uint16_t)a, (int16_t)b, (int8_t)c);
            else if (strcmp(word, "gps") == 0)
                g_gps_fix = a;
            else
                return 2;
            printf("ok\n");
        }
        fflush(stdout);
    }
    return 0;
}

/* ---- timing ---- */
static void test_port(void)
{
    CHECK_EQ(fake_uart_baud(HAL_UART_2), 57600);
    CHECK_EQ(fake_uart_init_count(HAL_UART_2), 1);  /* nobody else opened it */
    mav_link_init();
    CHECK_EQ(fake_uart_init_count(HAL_UART_2), 1);
}

/* Telemetry alone must leave most of the air time free for the other side. */
static void test_downlink_load(void)
{
    fake_uart_tx_clear(HAL_UART_2);
    run_ms(10000);
    uint32_t n = fake_uart_tx_len(HAL_UART_2);
    printf("       telemetry %u bytes/s of 5760\n", n / 10U);
    CHECK(n > 1000U);
    CHECK(n / 10U < 5760U / 5U);
    for (uint32_t i = 0; i < n; )               /* whole raw MAVLink v2 packets */
    {
        CHECK_EQ(fake_uart_tx(HAL_UART_2)[i], 0xFD);
        i += 12U + fake_uart_tx(HAL_UART_2)[i + 1U];
        CHECK(i <= n);
    }
}

/* While bytes keep arriving the board waits, but not for ever. */
static void test_listens_first(void)
{
    uint8_t junk[8] = { 0 };
    run_ms(2000);
    fake_uart_tx_clear(HAL_UART_2);
    uint32_t packets = 0;
    for (int i = 0; i < 500; i++)               /* 1 s of non-stop input */
    {
        uint32_t before = fake_uart_tx_len(HAL_UART_2);
        fake_uart_push_rx(HAL_UART_2, junk, sizeof(junk));
        run_ms(2);
        packets += fake_uart_tx_len(HAL_UART_2) > before;
    }
    CHECK(packets >= 2U && packets <= 4U);      /* one per 300 ms */
}

static void test_does_nothing_on_a_dead_port(void)
{
    fake_uart_set_nb_space(HAL_UART_2, 0);      /* nothing can be written */
    run_ms(3000);
    fake_uart_set_nb_space(HAL_UART_2, FAKE_UART_BUF);
    fake_uart_tx_clear(HAL_UART_2);
    run_ms(2000);
    CHECK(fake_uart_tx_len(HAL_UART_2) > 0U);
}

int main(int argc, char **argv)
{
    if (argc > 1 && strcmp(argv[1], "--serve") == 0)
        return serve();
    boot();
    RUN(test_port);
    RUN(test_downlink_load);
    RUN(test_listens_first);
    RUN(test_does_nothing_on_a_dead_port);
    TEST_MAIN_END();
}
