/***********************************************************************************
 * FILE ID         : test_tune_link_not_safe.c
 * PROJECT         : LATTICE - ARIES V3
 * DESCRIPTION     : Host test of app/src/tune_link.c when the self-test failed
 *                   (NOT_SAFE): the app is told why, nothing can be changed,
 *                   the event history still works.
 ***********************************************************************************/
#include "tune_link_helpers.h"
#include "fake_orchestrator.h"
#include "params.h"
#include "events.h"

static frame_t F[200];

static void test_not_safe(void)
{
    tune_link_begin_startup();
    events_post(EV_CRITICAL, EV_SELFTEST_FAIL, 0x0C, 0);
    tune_link_set_not_safe(0x0C);          /* baro + receiver */
    h_frames(UART_ESP, F, 200, NULL);
    h_pump(250);
    int n = h_frames(UART_ESP, F, 200, NULL);
    const frame_t *hb = h_find(F, n, T_HEARTBEAT);
    CHECK(hb != NULL);
    if (!hb) return;
    CHECK_EQ(hb->p[1], 5);                 /* NOT_SAFE */
    CHECK_EQ(hb->p[3], 0x0C);
    CHECK_EQ(hb->p[2], 0);

    fix16_t before = g_fake_orch.iterm_takeoff;
    uint8_t set[6] = { 21, 0, 40, 0, 0, 0 };
    h_send(UART_ESP, C_SET, set, 6);
    h_send(UART_ESP, C_SAVE, NULL, 0);
    h_send(UART_ESP, C_PING, NULL, 0);
    h_pump(5);
    n = h_frames(UART_ESP, F, 200, NULL);
    const frame_t *a = h_find_ack(F, n, C_SET);
    CHECK(a && a->p[1] == 4);              /* flight control not running */
    a = h_find_ack(F, n, C_SAVE);
    CHECK(a && a->p[1] == 4);
    a = h_find_ack(F, n, C_PING);
    CHECK(a && a->p[1] == 0);
    CHECK_EQ(g_fake_orch.iterm_takeoff, before);
    CHECK_EQ(fake_flash_erase_count(), 0);

    uint8_t from[2] = { 1, 0 };
    h_send(UART_ESP, C_EVENTS, from, 2);
    h_pump(10);
    n = h_frames(UART_ESP, F, 200, NULL);
    const frame_t *e = h_find(F, n, T_EVENT);
    CHECK(e && e->p[7] == EV_SELFTEST_FAIL);
}

int main(void)
{
    fake_uart_reset();
    fake_flash_reset();
    fake_time_set_us(1000000);
    fake_orch_reset();
    params_init();
    RUN(test_not_safe);
    TEST_MAIN_END();
}
