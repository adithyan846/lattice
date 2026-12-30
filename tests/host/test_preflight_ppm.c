/***********************************************************************************
 * FILE ID         : test_preflight_ppm.c
 * PROJECT         : LATTICE - ARIES V3
 * DESCRIPTION     : Host test of the PPM build (RC=ppm) from power-on: receiver on
 *                   GPIO3, GPS on UART1, radio on UART2.  Real self test, then the
 *                   real flight loop with a transmitter that is switched off and on.
 ***********************************************************************************/
#include "test.h"
#include "fake_hal.h"
#include "fake_sensors.h"
#include "events.h"
#include "gps.h"
#include "mav_link.h"
#include "orchestrator.h"
#include "params.h"
#include "preflight.h"
#include "rc_input.h"
#include "tune_link.h"

static uint32_t now_ms(void) { return (uint32_t)hal_time_ms(); }

static bool console_has(const char *s)
{
    static char text[FAKE_UART_BUF + 1U];
    uint32_t n = fake_uart_tx_len(HAL_UART_0);
    memcpy(text, fake_uart_tx(HAL_UART_0), n);
    text[n] = '\0';
    return strstr(text, s) != NULL;
}

static void test_self_test_uses_the_right_ports(void)
{
    preflight_result_t r;
    preflight_run(&r);
    CHECK_EQ(fake_edge_pin(), 3);
    CHECK(console_has("GPIO3 (J2 pin 16)"));        /* receiver wiring advice */
    CHECK(gps_enabled());
    CHECK(r.gps != PREFLIGHT_SKIP);                 /* the GPS is looked for ... */
    printf("       UART1 opened %u times\n", fake_uart_init_count(HAL_UART_1));
    CHECK(fake_uart_init_count(HAL_UART_1) >= 4);   /* ... on UART1, at 4 baud rates */
    CHECK(console_has("on UART1)"));
    CHECK(!console_has("UART2 RX"));
    CHECK_EQ(fake_uart_baud(HAL_UART_2), 57600);    /* the radio is left alone */
    CHECK_EQ(fake_uart_init_count(HAL_UART_2), 1);
}

/* ---- transmitter ---- */
typedef enum { OFF, ON, BROKEN } tx_t;
static uint16_t g_throttle = 1000, g_arm = 1000;
static uint32_t g_edge_us;

/* A 22.5 ms frame.  BROKEN: only 7 channels. */
static void send_frame(tx_t tx)
{
    const uint16_t ch[8] = { 1500, 1500, g_throttle, 1500, g_arm, 1000, 1000, 1000 };
    uint32_t used = 0;
    for (int i = 0; i < (tx == ON ? 8 : 7); i++)
    {
        g_edge_us += ch[i];
        used += ch[i];
        fake_edge_push(g_edge_us, false);
    }
    g_edge_us += 22500U - used;
    fake_edge_push(g_edge_us, false);
}

/* Runs the loop; returns how many ms the drone stayed armed. */
static uint32_t run(tx_t tx, uint32_t ms)
{
    uint32_t start = now_ms(), armed = 0;
    if ((int32_t)(hal_time_us() - g_edge_us) > 0)
    {
        g_edge_us = hal_time_us();
        if (tx != OFF)
            fake_edge_push(g_edge_us, false);
    }
    while (now_ms() - start < ms)
    {
        while (tx != OFF && (int32_t)(g_edge_us - hal_time_us()) < 5000)
            send_frame(tx);
        orchestrator_step();
        if (orchestrator_is_armed())
            armed = now_ms() - start;
    }
    return armed;
}

static void arm(void)
{
    g_throttle = 1000;
    g_arm = 1000;
    run(ON, 300);
    g_arm = 2000;
    run(ON, 100);
    g_throttle = 1150;
    run(ON, 300);
    CHECK(orchestrator_is_armed());
}

static bool find_event(uint16_t after, uint8_t code, event_t *out)
{
    bool found = false;
    for (uint16_t s = after; s != events_latest(); )
    {
        event_t e;
        if (events_get(++s, &e) && e.code == code)
        {
            *out = e;
            found = true;
        }
    }
    return found;
}

static void test_transmitter_off_and_on(void)
{
    event_t e;
    g_imu_there = true;
    (void)orchestrator_init();
    params_init();
    tune_link_set_running();
    run(ON, 5000);                              /* gyro calibration */
    arm();

    uint16_t mark = events_latest();
    uint32_t armed = run(OFF, 1000);
    printf("       pulses stop: disarmed after %u ms\n", armed);
    CHECK(armed >= 300 && armed <= 500);
    CHECK(find_event(mark, EV_RC_LOST, &e));
    CHECK(e.value >= 390 && e.value <= 500);    /* plus: silence */

    CHECK_EQ(run(ON, 500), 0);                  /* switch still ON: stays disarmed */
    CHECK(find_event(mark, EV_RC_RESTORED, &e));
    CHECK_EQ(e.aux, 1);
    CHECK(e.value >= 1000 && e.value <= 1300);
}

static void test_broken_frames_are_a_loss_too(void)
{
    event_t e;
    arm();
    uint16_t mark = events_latest();
    uint32_t armed = run(BROKEN, 1000);
    CHECK(armed >= 300 && armed <= 500);
    CHECK(find_event(mark, EV_RC_LOST, &e));
    CHECK(e.value <= -390 && e.value >= -500);  /* minus: pulses, but no good frame */
    run(ON, 300);
    CHECK(find_event(mark, EV_RC_RESTORED, &e));
    CHECK_EQ(e.aux, 2);
}

/* No GPS connected: every 15 s the disarmed loop stands still for over a second
 * to look for it.  That must not be recorded as a lost receiver. */
static void test_gps_search_is_no_receiver_loss(void)
{
    event_t e;
    uint32_t searches = fake_uart_init_count(HAL_UART_1);
    g_throttle = 1000;
    g_arm = 1000;
    run(ON, 300);
    uint16_t mark = events_latest();
    run(ON, 40000);
    CHECK(fake_uart_init_count(HAL_UART_1) > searches);
    CHECK(!find_event(mark, EV_RC_LOST, &e));
    CHECK(!find_event(mark, EV_RC_RESTORED, &e));
}

/* The danger described in NOTE_rx.md, written down as a fact: a receiver that
 * repeats its last values after the transmitter is gone keeps the drone ARMED.
 * Firmware cannot see it in PPM.  The receiver must be set to stop its pulses. */
static void test_repeated_old_values_are_not_noticed(void)
{
    arm();
    CHECK(run(ON, 5000) >= 4990);
    g_arm = 1000;
    run(ON, 100);
    CHECK(!orchestrator_is_armed());
}

static void test_arm_switch_stops_within_a_frame(void)
{
    arm();
    g_arm = 1000;
    CHECK(run(ON, 100) <= 55);                  /* a frame under way + one frame + gap */
}

int main(void)
{
    fake_uart_reset();
    fake_flash_reset();
    fake_pwm_reset();
    fake_edge_reset();
    fake_time_set_us(1000000);
    fake_time_auto_us(20);
    RUN(test_self_test_uses_the_right_ports);
    RUN(test_transmitter_off_and_on);
    RUN(test_broken_frames_are_a_loss_too);
    RUN(test_gps_search_is_no_receiver_loss);
    RUN(test_repeated_old_values_are_not_noticed);
    RUN(test_arm_switch_stops_within_a_frame);
    TEST_MAIN_END();
}
